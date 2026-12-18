-- TrueWake Main App, Live UI, 3D Wake Visualizer & CSV Telemetry Logger
-- Measures real vehicle geometry and live CSP aero, computes curved wake
-- forces, streams them to the 333 Hz physics worker/bridge, and optionally
-- logs 20 Hz CSV telemetry for verification.

local carProfiles = require('car_profiles')
local wakeMath = require('wake_math')
local autoSim = require('auto_sim')
local telemetryLogger = require('telemetry_logger')
local vpmSolver = require('vpm_solver')
local aeroSysId = require('aero_sysid')
local gpuFluid = require('gpu_fluid')
local sensoryFx = require('sensory_fx')
local bakedCfd = require('baked_cfd')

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

local aeroAdv = require('aero_advanced')
carProfiles.setSysIdProvider(aeroSysId)

local STATUS_STANDBY = 0
local STATUS_ACTIVE_CAR_BRIDGE = 1
local STATUS_EXTENDED_REQUIRED = 2
local STATUS_ERROR = 3
local STATUS_ACTIVE_WORKER = 4
local STATUS_DISALLOWED = 5
local STATUS_WORKER_BLOCKED = 6
local STATUS_ACTIVE_APP_DIRECT = 7

local PLAYER_CAR_INDEX = 0
local MAX_MULTI_SLOTS = 24
local BRIDGE_TIMEOUT_SEC = 0.50
local CSV_INTERVAL_SEC = 0.05 -- 20 Hz logging
local MAX_FORCE_N = 15000.0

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

local DEFAULTS = {
  enabled = true,
  injectForces = true,
  injectAiWake = true,
  activeThermal = true,
  debiasNativeSlip = true,
  useVpm = true,
  useSysId = true,
  injectWheelHubs = true,
  physicalBrakeFade = true,
  activeTyreThermal = true,
  useGpuFluid = true,
  showGpuHeatmap = false,
  useCfdSidecar = true,
  sensoryAudio = true,
  sensoryFfb = true,
  showWakeRadar = false,
  logRateHz = 0,
  downforceLossPct = 100,
  slipstreamGainPct = 100,
  buffetingPct = 100,
  groundEffectPct = 100,
  yawCrosswindPct = 100,
  wheelBrakeAeroPct = 100,
  thermalRainPct = 100,
  wakeLength = 1.5,
  showDebug3D = false,
  autoRecordCsv = false,
  showAdvancedTelemetry = true,
  abGapMeters = 12.0,
  abPhaseSec = 5.0,
  simGapMeters = 12.0,
  simDurationSec = 25.0,
  simLaunchKmh = 130.0,
}

local settings
if type(ac.storage) == 'function' then
  settings = ac.storage({
    enabled = DEFAULTS.enabled,
    injectForces = DEFAULTS.injectForces,
    injectAiWake = DEFAULTS.injectAiWake,
    activeThermal = DEFAULTS.activeThermal,
    debiasNativeSlip = DEFAULTS.debiasNativeSlip,
    useVpm = DEFAULTS.useVpm,
    useSysId = DEFAULTS.useSysId,
    injectWheelHubs = DEFAULTS.injectWheelHubs,
    physicalBrakeFade = DEFAULTS.physicalBrakeFade,
    activeTyreThermal = DEFAULTS.activeTyreThermal,
    useGpuFluid = DEFAULTS.useGpuFluid,
    showGpuHeatmap = DEFAULTS.showGpuHeatmap,
    useCfdSidecar = DEFAULTS.useCfdSidecar,
    sensoryAudio = DEFAULTS.sensoryAudio,
    sensoryFfb = DEFAULTS.sensoryFfb,
    showWakeRadar = DEFAULTS.showWakeRadar,
    logRateHz = DEFAULTS.logRateHz,
    downforceLossPct = DEFAULTS.downforceLossPct,
    slipstreamGainPct = DEFAULTS.slipstreamGainPct,
    buffetingPct = DEFAULTS.buffetingPct,
    groundEffectPct = DEFAULTS.groundEffectPct,
    yawCrosswindPct = DEFAULTS.yawCrosswindPct,
    wheelBrakeAeroPct = DEFAULTS.wheelBrakeAeroPct,
    thermalRainPct = DEFAULTS.thermalRainPct,
    wakeLength = DEFAULTS.wakeLength,
    showDebug3D = DEFAULTS.showDebug3D,
    autoRecordCsv = DEFAULTS.autoRecordCsv,
    showAdvancedTelemetry = DEFAULTS.showAdvancedTelemetry,
    abGapMeters = DEFAULTS.abGapMeters,
    abPhaseSec = DEFAULTS.abPhaseSec,
    simGapMeters = DEFAULTS.simGapMeters,
    simDurationSec = DEFAULTS.simDurationSec,
    simLaunchKmh = DEFAULTS.simLaunchKmh,
  })
else
  settings = {
    enabled = DEFAULTS.enabled,
    injectForces = DEFAULTS.injectForces,
    injectAiWake = DEFAULTS.injectAiWake,
    activeThermal = DEFAULTS.activeThermal,
    debiasNativeSlip = DEFAULTS.debiasNativeSlip,
    useVpm = DEFAULTS.useVpm,
    useSysId = DEFAULTS.useSysId,
    injectWheelHubs = DEFAULTS.injectWheelHubs,
    physicalBrakeFade = DEFAULTS.physicalBrakeFade,
    activeTyreThermal = DEFAULTS.activeTyreThermal,
    useGpuFluid = DEFAULTS.useGpuFluid,
    showGpuHeatmap = DEFAULTS.showGpuHeatmap,
    useCfdSidecar = DEFAULTS.useCfdSidecar,
    sensoryAudio = DEFAULTS.sensoryAudio,
    sensoryFfb = DEFAULTS.sensoryFfb,
    showWakeRadar = DEFAULTS.showWakeRadar,
    logRateHz = DEFAULTS.logRateHz,
    downforceLossPct = DEFAULTS.downforceLossPct,
    slipstreamGainPct = DEFAULTS.slipstreamGainPct,
    buffetingPct = DEFAULTS.buffetingPct,
    groundEffectPct = DEFAULTS.groundEffectPct,
    yawCrosswindPct = DEFAULTS.yawCrosswindPct,
    wheelBrakeAeroPct = DEFAULTS.wheelBrakeAeroPct,
    thermalRainPct = DEFAULTS.thermalRainPct,
    wakeLength = DEFAULTS.wakeLength,
    showDebug3D = DEFAULTS.showDebug3D,
    autoRecordCsv = DEFAULTS.autoRecordCsv,
    showAdvancedTelemetry = DEFAULTS.showAdvancedTelemetry,
    abGapMeters = DEFAULTS.abGapMeters,
    abPhaseSec = DEFAULTS.abPhaseSec,
    simGapMeters = DEFAULTS.simGapMeters,
    simDurationSec = DEFAULTS.simDurationSec,
    simLaunchKmh = DEFAULTS.simLaunchKmh,
  }
end

local solveSettings = {
  enabled = true,
  downforceLossScale = 1.0,
  slipstreamScale = 1.0,
  buffetingScale = 1.0,
  wakeLengthSec = 1.5,
  ghostActive = false,
  ghostGapM = 12.0,
  debiasNativeSlip = true,
  thermalRainScale = 1.0,
}

local advLiveAero = {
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

-- Live telemetry snapshot (updated from wakeMath + aeroAdv pre-allocated results)
local telemetry = {
  frontWashN = 0,
  rearWashN = 0,
  slipstreamN = 0,
  buffetingXN = 0,
  buffetingYN = 0,
  frontLatForceN = 0,
  rearLatForceN = 0,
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
  floorStallPct = 0,
  floorStalled = false,
  frontRH = 0,
  rearRH = 0,
  aeroYawDeg = 0,
  crosswindForceN = 0,
  drsLagFrac = 0,
  brakeTempC = 45,
  brakeDuctDragN = 0,
  wheelWakeDragN = 0,
  tireSquirtLossN = 0,
  emitterCL = 0,
  emitterCD = 0,
  emitterDRS = false,
  emitterSource = 'None',
  liveFrontDFN = 0,
  liveRearDFN = 0,
  liveDragN = 0,
  liveFrontCL = 0,
  liveRearCL = 0,
  liveCD = 0,
  airDensity = 1.225,
  frontTyreLoadN = 0,
  rearTyreLoadN = 0,
  tyreAeroDeltaN = 0,
  aeroSource = 'Geometry Est.',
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
  cmdFrontLiftN = 0,
  cmdRearLiftN = 0,
  cmdDragThrustN = 0,
  cmdFrontLatN = 0,
  cmdRearLatN = 0,
  injectActive = false,
  geFrontLiftN = 0,
  geRearLiftN = 0,
  geDragThrustN = 0,
  rakeMm = 0,
  frontRHVelMs = 0,
  rearRHVelMs = 0,
  yawFrontLiftN = 0,
  yawRearLiftN = 0,
  yawDragN = 0,
  crosswindFrontLatN = 0,
  crosswindRearLatN = 0,
  wakeFrontLatN = 0,
  wakeRearLatN = 0,
  drsLagRearLiftN = 0,
  drsLagDragThrustN = 0,
  brakeFrontLiftN = 0,
  aeroBalanceFrontPct = 0,
  throttlePct = 0,
  brakePct = 0,
  drivetrainPower = 0,
  slipstreamKw = 0,
  flNdSlip = 0,
  frNdSlip = 0,
  rlNdSlip = 0,
  rrNdSlip = 0,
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
  trailFrontWashN = 0,
  trailRearWashN = 0,
  trailSlipstreamN = 0,
  tyrePlumeWashF = 0,
  tyrePlumeWashM = 0,
  bowWaveRearLiftN = 0,
  bowWaveDragThrustN = 0,
  strouhalHz = 0,
  sprayDragN = 0,
  nativeAcSlipPct = 0,
  baseAirDensity = 1.225,
  rawEpsQPct = 0,
  netEpsQPct = 0,
  nativeAcSlipN = 0,
  totalSlipstreamN = 0,
  totalSlipGainPct = 0,
  wakeBodyVertOffsetM = 0,
  rollDeg = 0,
  rollAsymLiftN = 0,
  kerbImpulseLossN = 0,
  frontFlapStallN = 0,
  beamWingStallN = 0,
  magnusFrontLiftN = 0,
  magnusRearLiftN = 0,
  simWaterTempC = 90.0,
  radCoolDeficitPct = 0,
  engineRestrictorPct = 0,
  brakeFadePct = 0,
  ownRainDragN = 0,
  cmdFLLiftN = 0,
  cmdFRLiftN = 0,
  cmdRLLiftN = 0,
  cmdRRLiftN = 0,
  rlsSamples = 0,
  rlsConfidence = 0,
  lutActive = false,
  surfCLFW = 0,
  surfCLFloor = 0,
  surfCLDiff = 0,
  surfCLRW = 0,
  rlsScale = 1.0,
  rlsCacheLoaded = false,
  vpmActiveFils = 0,
  vpmVorticity = 0,
  brakeFadeForceN = 0,
  brakeFadeLatN = 0,
  tyreDirtyHeatC = 0,
  wallProximityPct = 0,
  wallDistL = 99.0,
  wallDistR = 99.0,
  plankWearMm = 0,
  aeroRollMomentNm = 0,
  aeroPitchMomentNm = 0,
  aeroYawMomentNm = 0,
  brakeTempL = 45,
  brakeTempR = 45,
  brakeFadeDiffPct = 0,
  windGustMs = 0,
  activeMultiSlots = 0,
  solveMs = 0,
}

-- Session & worker lifecycle state
local sessionInitialized = false
local lastCarsCount = -1
local lastSimTime = -1.0
local workerAttempted = false

-- Current-track compatibility state (inspected once on session start, zero per-frame IO)
local TRACK_MARKER_START = '; --- TrueWake Start ---'
local TRACK_COMPAT_BLOCK = '; --- TrueWake Start ---\n[_SCRIPTING_PHYSICS]\nALLOW_APPS = 1\n; --- TrueWake End ---\n'
local trackExtDir = ''
local trackConfigPath = ''
local trackHasTrueWakeBlock = false
local trackAllowsApps = false
local trackActionMsg = ''
local trackActionIsError = false
local trackId = 'unknown'

-- Universal Cross-Track & Cross-Car Auto-Check state
local autoCheck = {
  ran = false,
  postConnectDone = false,
  status = 'PENDING',
  trackId = 'unknown',
  trackCompat = false,
  splineOk = false,
  splineLenM = 0,
  injectionOk = false,
  injectionLabel = 'Checking...',
  playerAeroSource = 'Unknown',
  playerCL = 0,
  playerCD = 0,
  hasRideHeight = false,
  hasDRS = false,
  hasBrakeTemps = false,
  isOpenWheel = false,
  groundEffectPct = 0,
  carsChecked = 0,
  cspEmitCount = 0,
  wingEmitCount = 0,
  geomEmitCount = 0,
  summary = 'Running check...',
}

local checkLiveAero = {
  frontDownforceN = 0, rearDownforceN = 0, dragN = 0,
  frontCL = 0, rearCL = 0, totalCL = 0, cd = 0, q = 0, airDensity = 1.225,
  frontTyreLoadN = 0, rearTyreLoadN = 0, tyreAeroDeltaN = 0,
  drsActive = false, wingAngleDelta = 0, frontRH = 0, rearRH = 0,
  source = 'Geometry Est.',
}
local checkEmitAero = {
  clTotal = 0, cdTotal = 0, diffuserCL = 0, wingCL = 0,
  emitFrontRH = 0.05, emitRearRH = 0.065, emitRakeMm = 15.0,
  diffuserHeight = 0.22, wingHeight = 0.82, diffuserRadius = 0.78,
  drsActive = false, wheelWakeFactor = 0.35,
  span = 1.7, wakeHeightOffset = 0.5, source = 'Geom',
}

local advSettings = {
  enabled = true,
  groundEffectScale = 1.0,
  yawCrosswindScale = 1.0,
  wheelBrakeAeroScale = 1.0,
  thermalRainScale = 1.0,
  injectWheelHubs = true,
  physicalBrakeFade = true,
}

-- Automated A/B Validation Bench state (zero per-frame allocations)
local AB_MIN_SPEED_KMH = 100.0
local abActive = false
local abPhase = 'OFF' -- 'OFF' | 'CLEAN_AIR' | 'GHOST_WAKE'
local abPhaseTimer = 0
local abCycleCount = 0
local abAutoStartedCsv = false
local prevSpeedMs = 0
local hasPrevSpeed = false
local longAccelMs2 = 0

local abCleanSamples = 0
local abCleanSumSpeed = 0
local abCleanSumFrontLoad = 0
local abCleanSumRearLoad = 0
local abCleanSumAccel = 0

local abCleanSnapValid = false
local abCleanSnapSpeed = 0
local abCleanSnapFrontLoad = 0
local abCleanSnapRearLoad = 0
local abCleanSnapAccel = 0

local abWakeSamples = 0
local abWakeSumSpeed = 0
local abWakeSumFrontLoad = 0
local abWakeSumRearLoad = 0
local abWakeSumFrontWash = 0
local abWakeSumRearWash = 0
local abWakeSumSlip = 0
local abWakeSumAccel = 0

local abSummary = {
  valid = false,
  avgSpeedClean = 0,
  avgSpeedWake = 0,
  expectedFrontDropN = 0,
  expectedRearDropN = 0,
  measuredFrontLoadDeltaN = 0,
  measuredRearLoadDeltaN = 0,
  avgSlipN = 0,
  accelDeltaMs2 = 0,
}

-- Hands-Free Real-Car Auto Sim UI state
local simAutoStartedCsv = false
local simErrorMsg = ''

-- CSV pacing & Pre-allocated v3.0 Multi-Car Pool (zero per-frame allocations)
local csvNextLogTime = 0
local lastSolveMs = 0

local runtimeState = {
  lastError = '',
  lastLoggedErr = '',
  playerHadRestrictor = false,
}
local v4State = {
  lastTyreHeatTime = -10.0,
  lastEngineWearTime = -10.0,
  sidecarActive = false,
  sidecarFps = 0,
  sidecarFLN = 0,
  sidecarDragN = 0,
  gpuActive = false,
  cfdProbeAttempted = false,
  lastOutHb = 0,
  lastOutClock = 0,
  cacheStatusMsg = '',
  uiTab = 1,
  colTabActive = rgbm(0.18, 0.50, 0.82, 1.0),
  colTabIdle = rgbm(0.20, 0.22, 0.26, 0.90),
}
local cfdShm = {
  inRef = nil,
  outRef = nil,
  magic = 0x54574334,
  version = 4,
}
local aiHadRestrictor = {}
for ci = 0, 63 do
  aiHadRestrictor[ci] = false
end

local multiSlots = {}
for s = 0, MAX_MULTI_SLOTS - 1 do
  multiSlots[s] = {
    active = false,
    carIdx = -1,
    role = 'AI_NEAR',
    wakeRes = nil,
    advRes = nil,
    vpmRes = nil,
    sysidRes = nil,
    sidecarDragN = 0,
    frontWashN = 0,
    rearWashN = 0,
    slipstreamN = 0,
    cmdFrontLiftN = 0,
    cmdRearLiftN = 0,
    cmdDragThrustN = 0,
  }
end

local candIdx = {}
local candDistSq = {}
for ci = 1, 64 do
  candIdx[ci] = -1
  candDistSq[ci] = 1e12
end

local trailView = {
  active = false,
  carIdx = -1,
  name = 'None',
  distM = 999.0,
  frontWashN = 0,
  rearWashN = 0,
  slipstreamN = 0,
  deficitPct = 0,
  tyreWashF = 0,
  waterTempC = 90.0,
}

local loggerCtx = {
  trackId = 'unknown',
  abPhase = 'OFF',
  longAccelMs2 = 0,
  statusCode = STATUS_STANDBY,
  telemetry = telemetry,
  advRes = nil,
  wakeRes = nil,
  vpmRes = nil,
  sysidRes = nil,
  carProfiles = carProfiles,
  wakeMath = wakeMath,
  autoSim = autoSim,
  multiCount = 0,
  multiSlots = multiSlots,
  engineLife = 1000.0,
  gpuFluidActive = false,
  sidecarActive = false,
  sidecarFps = 0,
  sidecarFLN = 0,
  sidecarDragN = 0,
  logTargetHz = 0,
  workerTickUs = 0,
  solveMs = 0,
}

-- Pre-allocated colors for UI badges and bars
local colActive = rgbm(0.22, 0.88, 0.45, 1.0)
local colWarn = rgbm(0.96, 0.72, 0.18, 1.0)
local colError = rgbm(0.95, 0.30, 0.28, 1.0)
local colMuted = rgbm(0.62, 0.65, 0.70, 1.0)
local colInfo = rgbm(0.42, 0.80, 0.98, 1.0)
local colBarFront = rgbm(0.95, 0.38, 0.24, 1.0)
local colBarRear = rgbm(0.95, 0.64, 0.22, 1.0)
local colBarSlip = rgbm(0.26, 0.78, 0.96, 1.0)
local barSize = vec2(-1, 8)

-- Pre-allocated vectors for Tier-2 direct app physics fallback (zero GC)
local appPosFront = vec3(0, 0, 1.40)
local appPosRear = vec3(0, 0, -1.40)
local appPosCG = vec3(0, 0, 0)
local appForceFront = vec3(0, 0, 0)
local appForceRear = vec3(0, 0, 0)
local appForceCG = vec3(0, 0, 0)
local appZeroVec = vec3(0, 0, 0)
local appDirectProbed = false
local appDirectOk = false

local function injectAppDirectForces()
  physics.addForce(0, appPosFront, true, appForceFront, true)
  physics.addForce(0, appPosRear, true, appForceRear, true)
  physics.addForce(0, appPosCG, true, appForceCG, true)
end

-- Pre-allocated vectors & colors for 3D wake ribbon rendering (zero GC)
local pA = vec3(0, 0, 0)
local pB = vec3(0, 0, 0)
local pAL = vec3(0, 0, 0)
local pAR = vec3(0, 0, 0)
local pBL = vec3(0, 0, 0)
local pBR = vec3(0, 0, 0)
local pDiffA = vec3(0, 0, 0)
local pDiffB = vec3(0, 0, 0)
local ribbonColor = rgbm(1.0, 0.45, 0.15, 0.25)
local railColor = rgbm(1.0, 0.55, 0.20, 0.65)
local centerColor = rgbm(1.0, 0.85, 0.30, 0.80)
local diffColor = rgbm(0.15, 0.95, 1.0, 0.85)
local d3 = {
  sAL = vec3(0, 0, 0), sAR = vec3(0, 0, 0), sBL = vec3(0, 0, 0), sBR = vec3(0, 0, 0),
  vAL = vec3(0, 0, 0), vAR = vec3(0, 0, 0), vBL = vec3(0, 0, 0), vBR = vec3(0, 0, 0),
  slipQuadCol = rgbm(0.12, 0.78, 1.0, 0.20),
  slipRailCol = rgbm(0.22, 0.95, 1.0, 0.82),
  vortCol = rgbm(1.0, 0.42, 0.12, 0.90),
  ribCol = rgbm(1.0, 0.72, 0.28, 0.38),
}
local trackCtx = {
  sector = 'Track',
  distM = 0.0,
  elevM = 0.0,
  gradePct = 0.0,
  bankDeg = 0.0,
  curvInvM = 0.0,
  radiusM = 9999.0,
  zoneType = 'STRAIGHT',
  latNorm = 0.0,
  upcomingTurnM = 999.0,
  pPrev = vec3(0, 0, 0),
  pCur = vec3(0, 0, 0),
  pNext = vec3(0, 0, 0),
}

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

---@param v any
---@return number
local function safeNum(v)
  if type(v) == 'number' and v == v then
    return v
  end
  return 0
end

---@param text string
---@return string
local function stopCsvRecording()
  telemetryLogger.stop()
end

local function startCsvRecording()
  csvNextLogTime = 0
  telemetryLogger.start()
end

---Check whether ext_config.ini text grants [_SCRIPTING_PHYSICS] ALLOW_APPS = 1.
---@param text string|nil
---@return boolean
local function hasAllowAppsEnabled(text)
  if not text or text == '' then
    return false
  end
  local normalized = string.gsub(text, '\r\n', '\n')
  local inPhysicsSection = false
  for line in string.gmatch(normalized .. '\n', '([^\n]*)\n') do
    local trimmed = string.match(line, '^%s*(.-)%s*$') or ''
    local firstChar = string.sub(trimmed, 1, 1)
    if trimmed ~= '' and firstChar ~= ';' and firstChar ~= '#' then
      local section = string.match(trimmed, '^%[([^%]]+)%]')
      if section then
        inPhysicsSection = (string.upper(section) == '_SCRIPTING_PHYSICS')
      elseif inPhysicsSection then
        local key, val = string.match(trimmed, '^([%w_]+)%s*=%s*(.+)$')
        if key and string.upper(key) == 'ALLOW_APPS' then
          local numVal = string.match(val, '^(%d+)')
          if numVal == '1' then
            return true
          end
        end
      end
    end
  end
  return false
end

---Strip any existing TrueWake marker block from ext_config.ini text.
---@param text string|nil
---@return string
local function stripTrueWakeBlock(text)
  if not text or text == '' then
    return ''
  end
  local normalized = string.gsub(text, '\r\n', '\n')
  local cleaned = string.gsub(normalized, '\n?; %-%-%- TrueWake Start %-%-%-.-; %-%-%- TrueWake End %-%-%-\n?', '\n')
  cleaned = string.gsub(cleaned, '^%s+', '')
  cleaned = string.gsub(cleaned, '%s+$', '')
  return cleaned
end

---Inspect current track's extension/ext_config.ini once on session start.
local function inspectCurrentTrackCompat()
  trackExtDir = ''
  trackConfigPath = ''
  trackHasTrueWakeBlock = false
  trackAllowsApps = false

  if type(ac.getFolder) ~= 'function' or not ac.FolderID or not ac.FolderID.CurrentTrack then
    return
  end

  local ok, trackDir = pcall(ac.getFolder, ac.FolderID.CurrentTrack)
  if not ok or type(trackDir) ~= 'string' or trackDir == '' then
    return
  end

  trackId = string.match(trackDir, '([^/\\]+)$') or 'unknown'
  trackExtDir = trackDir .. '/extension'
  trackConfigPath = trackExtDir .. '/ext_config.ini'

  if io and type(io.fileExists) == 'function' and io.fileExists(trackConfigPath) then
    local content = io.load(trackConfigPath) or ''
    trackHasTrueWakeBlock = (string.find(content, TRACK_MARKER_START, 1, true) ~= nil)
    trackAllowsApps = hasAllowAppsEnabled(content)
  end
end

---Run universal cross-track & cross-car capability check (zero per-frame calls).
local function runAutoCheck()
  inspectCurrentTrackCompat()
  local sim = ac.getSim()
  local carsCount = (sim and sim.carsCount) or 0
  local trackLen = (sim and type(sim.trackLengthM) == 'number') and sim.trackLengthM or 0

  autoCheck.ran = true
  autoCheck.trackId = trackId
  autoCheck.trackCompat = trackAllowsApps
  autoCheck.splineLenM = trackLen
  autoCheck.splineOk = (trackLen > 50)

  local now = os.clock()
  local bridgeAlive = shared and shared.bridgeConnected and (now - shared.bridgeHeartbeat <= BRIDGE_TIMEOUT_SEC)
  local workerAlive = shared and shared.workerConnected and (now - shared.workerHeartbeat <= BRIDGE_TIMEOUT_SEC)
  local status = shared and shared.physicsStatus or STATUS_STANDBY
  autoCheck.injectionOk = (status == STATUS_ACTIVE_WORKER and workerAlive)
    or (status == STATUS_ACTIVE_CAR_BRIDGE and bridgeAlive)
    or (status == STATUS_ACTIVE_APP_DIRECT)
  if status == STATUS_ACTIVE_WORKER and workerAlive then
    autoCheck.injectionLabel = '333Hz Worker'
  elseif status == STATUS_ACTIVE_CAR_BRIDGE and bridgeAlive then
    autoCheck.injectionLabel = 'Car Bridge'
  elseif status == STATUS_ACTIVE_APP_DIRECT then
    autoCheck.injectionLabel = 'App Direct'
  else
    autoCheck.injectionLabel = 'Read-Only'
  end

  carProfiles.readLiveAero(PLAYER_CAR_INDEX, checkLiveAero)
  local pMetrics = carProfiles.getMetrics(PLAYER_CAR_INDEX)
  autoCheck.playerAeroSource = checkLiveAero.source or 'Geometry Est.'
  autoCheck.playerCL = checkLiveAero.totalCL or 0
  autoCheck.playerCD = checkLiveAero.cd or 0
  autoCheck.hasRideHeight = (checkLiveAero.frontRH > 0.001 or checkLiveAero.rearRH > 0.001)
  autoCheck.hasDRS = (pMetrics.hasDRS == true)
  autoCheck.hasBrakeTemps = (pMetrics.hasBrakeTemps == true)
  autoCheck.isOpenWheel = (pMetrics.isOpenWheel == true)
  autoCheck.groundEffectPct = (pMetrics.groundEffectFactor or 0.35) * 100.0

  local cspN, wingN, geomN = 0, 0, 0
  local oppCount = 0
  for i = 0, carsCount - 1 do
    if i ~= PLAYER_CAR_INDEX then
      if carProfiles.readEmitterAero(i, checkEmitAero) then
        oppCount = oppCount + 1
        if checkEmitAero.source == 'CSP' then
          cspN = cspN + 1
        elseif checkEmitAero.source == 'Wings' then
          wingN = wingN + 1
        else
          geomN = geomN + 1
        end
      end
    end
  end
  autoCheck.carsChecked = oppCount
  autoCheck.cspEmitCount = cspN
  autoCheck.wingEmitCount = wingN
  autoCheck.geomEmitCount = geomN

  if autoCheck.trackCompat and autoCheck.injectionOk and autoCheck.splineOk then
    autoCheck.status = 'PASS'
    autoCheck.summary = string.format('Track "%s" compatible | %s active | %d opponent wakes verified', trackId, autoCheck.injectionLabel, oppCount)
  elseif not autoCheck.trackCompat then
    autoCheck.status = 'WARN'
    if autoCheck.injectionOk then
      autoCheck.summary = string.format('333 Hz wake OK; click [Enable Physics on This Track] at top for "%s" AI Sim/Calib', trackId)
    else
      autoCheck.summary = string.format('Click [Enable Physics on This Track] at top for "%s" (333 Hz + AI Sim)', trackId)
    end
  else
    autoCheck.status = 'WARN'
    autoCheck.summary = string.format('Telemetry OK (%s); physics injection standby (%s)', autoCheck.playerAeroSource, autoCheck.injectionLabel)
  end
end

---Append reversible TrueWake physics opt-in block to current track's ext_config.ini.
local function enableCurrentTrackPhysics()
  if trackConfigPath == '' or not io or type(io.save) ~= 'function' then
    trackActionMsg = 'Current track path unavailable.'
    trackActionIsError = true
    return
  end

  if type(io.createDir) == 'function' then
    pcall(io.createDir, trackExtDir)
  end

  local existing = ''
  if type(io.fileExists) == 'function' and io.fileExists(trackConfigPath) then
    existing = io.load(trackConfigPath) or ''
  end

  local base = stripTrueWakeBlock(existing)
  local updated
  if base ~= '' then
    updated = base .. '\n\n' .. TRACK_COMPAT_BLOCK
  else
    updated = TRACK_COMPAT_BLOCK
  end

  local saved = io.save(trackConfigPath, updated, true)
  if saved then
    trackActionMsg = 'Enabled! Restart session once to activate 333 Hz physics.'
    trackActionIsError = false
    ac.log('[TrueWake] Added TrueWake physics opt-in to: ' .. trackConfigPath)
  else
    trackActionMsg = 'Failed to write ' .. trackConfigPath
    trackActionIsError = true
    ac.log('[TrueWake] Failed to write track config: ' .. trackConfigPath)
  end

  inspectCurrentTrackCompat()
end

---Remove only the TrueWake block from current track's ext_config.ini.
local function revertCurrentTrackPhysics()
  if trackConfigPath == '' or not io or type(io.fileExists) ~= 'function' then
    return
  end
  if not io.fileExists(trackConfigPath) then
    inspectCurrentTrackCompat()
    return
  end

  local existing = io.load(trackConfigPath) or ''
  local cleaned = stripTrueWakeBlock(existing)
  local ok = false

  if cleaned == '' then
    if type(io.deleteFile) == 'function' then
      ok = io.deleteFile(trackConfigPath)
    else
      ok = io.save(trackConfigPath, '', true)
    end
  else
    ok = io.save(trackConfigPath, cleaned .. '\n', true)
  end

  if ok then
    trackActionMsg = 'Reverted TrueWake block from current track.'
    trackActionIsError = false
    ac.log('[TrueWake] Reverted TrueWake physics opt-in from: ' .. trackConfigPath)
  else
    trackActionMsg = 'Failed to revert ' .. trackConfigPath
    trackActionIsError = true
  end

  inspectCurrentTrackCompat()
end

local function resetAbCleanAccum()
  abCleanSamples = 0
  abCleanSumSpeed = 0
  abCleanSumFrontLoad = 0
  abCleanSumRearLoad = 0
  abCleanSumAccel = 0
end

local function resetAbWakeAccum()
  abWakeSamples = 0
  abWakeSumSpeed = 0
  abWakeSumFrontLoad = 0
  abWakeSumRearLoad = 0
  abWakeSumFrontWash = 0
  abWakeSumRearWash = 0
  abWakeSumSlip = 0
  abWakeSumAccel = 0
end

local function startAbTest()
  if autoSim.isActive() then
    stopRealSim()
  end
  settings.enabled = true
  abActive = true
  abPhase = 'CLEAN_AIR'
  abPhaseTimer = 0
  abCycleCount = 0
  abCleanSnapValid = false
  abSummary.valid = false
  resetAbCleanAccum()
  resetAbWakeAccum()
  wakeMath.resetGhost()

  if not telemetryLogger.isRecording() then
    startCsvRecording()
    abAutoStartedCsv = telemetryLogger.isRecording()
  else
    abAutoStartedCsv = false
  end
  ac.log(string.format('[TrueWake A/B] Started Auto A/B Test (gap=%.1fm, phase=%.1fs).', settings.abGapMeters, settings.abPhaseSec))
end

local function stopAbTest()
  abActive = false
  abPhase = 'OFF'
  abPhaseTimer = 0
  wakeMath.resetGhost()
  if abAutoStartedCsv then
    abAutoStartedCsv = false
    stopCsvRecording()
  end
end

local function stopRealSim()
  autoSim.stop()
  if simAutoStartedCsv then
    simAutoStartedCsv = false
    stopCsvRecording()
  end
end

local function startRealSim()
  if abActive then
    stopAbTest()
  end
  simErrorMsg = ''
  settings.enabled = true

  local sim = ac.getSim()
  local ok, msg = autoSim.start(sim, carProfiles, settings)
  if not ok then
    simErrorMsg = msg or 'Cannot start real-car simulation.'
    return
  end

  if autoSim.consumeJustTeleported() then
    wakeMath.reset()
    aeroAdv.reset()
  end

  if not telemetryLogger.isRecording() then
    startCsvRecording()
    simAutoStartedCsv = telemetryLogger.isRecording()
  else
    simAutoStartedCsv = false
  end
end

local function startSuiteSim()
  if abActive then
    stopAbTest()
  end
  simErrorMsg = ''
  settings.enabled = true

  local sim = ac.getSim()
  local ok, msg = autoSim.startFullSuite(sim, carProfiles, settings)
  if not ok then
    simErrorMsg = msg or 'Cannot start v4.0 auto-test suite.'
    return
  end

  if autoSim.consumeJustTeleported() then
    wakeMath.reset()
    aeroAdv.reset()
    vpmSolver.reset()
    aeroSysId.reset()
  end

  if not telemetryLogger.isRecording() then
    startCsvRecording()
    simAutoStartedCsv = telemetryLogger.isRecording()
  else
    simAutoStartedCsv = false
  end
end

local function startCalibSim()
  if abActive then
    stopAbTest()
  end
  simErrorMsg = ''
  settings.enabled = true

  local sim = ac.getSim()
  local ok, msg = autoSim.startCalibrationBenchmark(sim, carProfiles, settings)
  if not ok then
    simErrorMsg = msg or 'Cannot start calibration benchmark.'
    return
  end

  if autoSim.consumeJustTeleported() then
    wakeMath.reset()
    aeroAdv.reset()
    vpmSolver.reset()
    aeroSysId.reset()
  end

  if not telemetryLogger.isRecording() then
    startCsvRecording()
    simAutoStartedCsv = telemetryLogger.isRecording()
  else
    simAutoStartedCsv = false
  end
end

---Attempt once to start CSP's native 333 Hz physics worker for force injection.
local function tryStartPhysicsWorker()
  if workerAttempted then
    return
  end
  workerAttempted = true

  if not physics or type(physics.startPhysicsWorker) ~= 'function' then
    ac.log('[TrueWake] physics.startPhysicsWorker unavailable in this CSP build.')
    return
  end

  if type(physics.allowed) == 'function' and not physics.allowed() then
    if shared then
      shared.physicsStatus = STATUS_DISALLOWED
    end
    ac.log('[TrueWake] physics.allowed() is false; running in Read-Only Telemetry mode.')
    return
  end

  local ok, err = pcall(physics.startPhysicsWorker, 'truewake_worker', {}, function(workerErr)
    if workerErr then
      ac.log('[TrueWake] Physics worker stopped with error: ' .. tostring(workerErr))
      if shared then
        shared.workerConnected = false
      end
    end
  end)

  if not ok then
    if shared then
      shared.physicsStatus = STATUS_DISALLOWED
    end
    ac.log('[TrueWake] Failed to launch truewake_worker: ' .. tostring(err))
  else
    ac.log('[TrueWake] Launched 333 Hz physics worker (truewake_worker).')
  end
end

local function resetThermalApis()
  if not physics or not physics.setCarRestrictor then
    return
  end
  if runtimeState.playerHadRestrictor then
    pcall(physics.setCarRestrictor, 0, 0.0)
    runtimeState.playerHadRestrictor = false
  end
  for ci = 1, 63 do
    if aiHadRestrictor[ci] then
      pcall(physics.setCarRestrictor, ci, 0.0)
      aiHadRestrictor[ci] = false
    end
  end
end

local function applyThermalApis(multiCount, allowInject, advRes0, simTime)
  local active = settings.enabled and allowInject and (settings.activeThermal == true) and (not abActive)
    and physics and physics.allowed and physics.allowed()
  if not active then
    resetThermalApis()
    return
  end

  if physics.setWaterTemperature and advRes0 then
    local wt0 = advRes0.simWaterTempC
    if wt0 and wt0 > 30.0 and wt0 < 160.0 then
      pcall(physics.setWaterTemperature, 0, wt0)
    end
  end
  if physics.setCarRestrictor and advRes0 then
    local rst0 = clamp((advRes0.engineRestrictorPct or 0) * 0.01, 0.0, 0.25)
    if rst0 > 0.001 then
      pcall(physics.setCarRestrictor, 0, rst0)
      runtimeState.playerHadRestrictor = true
    elseif runtimeState.playerHadRestrictor then
      pcall(physics.setCarRestrictor, 0, 0.0)
      runtimeState.playerHadRestrictor = false
    end
  end

  -- Dirty-air front tyre surface overheating (~4 Hz incremental surface nudge, keeps core intact)
  if settings.activeTyreThermal and physics.setTyresTemperature and advRes0 and (simTime - v4State.lastTyreHeatTime) >= 0.25 then
    local dirtyHeat = advRes0.tyreDirtyHeatC or 0
    if dirtyHeat > 0.25 then
      local c0 = ac.getCar(0)
      if c0 and c0.wheels and c0.wheels[0] and c0.wheels[1] then
        local t0 = safeNum(c0.wheels[0].tyreMiddleTemperature)
        local t1 = safeNum(c0.wheels[1].tyreMiddleTemperature)
        local opt = safeNum(c0.wheels[0].tyreOptimumTemperature)
        if opt < 40 then opt = 85 end
        if t0 > 15 and t1 > 15 then
          local dtH = clamp(simTime - v4State.lastTyreHeatTime, 0.1, 0.6)
          local avgF = 0.5 * (t0 + t1)
          local addC = clamp(dirtyHeat * 0.06 * dtH * 4.0, 0.0, 0.85)
          local targetF = clamp(avgF + addC, 20.0, opt + 26.0)
          pcall(physics.setTyresTemperature, 0, ac.Wheel.Front, targetF, 7)
        end
      end
    end
    v4State.lastTyreHeatTime = simTime
  end

  -- Gradual PU life degradation during sustained dirty-air overheating (>115 C) only when AC mechanical damage is enabled
  local assists = (ac and ac.getAssists) and ac.getAssists() or nil
  local dmgRate = (assists and type(assists.damageRate) == 'number') and assists.damageRate or 0.0
  if dmgRate > 0.01 and physics.setCarEngineLife and advRes0 and (advRes0.simWaterTempC or 90) > 115.0 and (simTime - v4State.lastEngineWearTime) >= 1.0 then
    v4State.lastEngineWearTime = simTime
    local c0 = ac.getCar(0)
    if c0 then
      local curLife = safeNum(c0.engineLifeLeft)
      if curLife > 55.0 then
        local nextLife = math.max(50.0, curLife - (advRes0.simWaterTempC - 115.0) * 0.15 * dmgRate)
        pcall(physics.setCarEngineLife, 0, nextLife)
      end
    end
  end

  if not settings.injectAiWake then
    if physics.setCarRestrictor then
      for ci = 1, 63 do
        if aiHadRestrictor[ci] then
          pcall(physics.setCarRestrictor, ci, 0.0)
          aiHadRestrictor[ci] = false
        end
      end
    end
    return
  end

  for s = 1, multiCount - 1 do
    local sl = multiSlots[s]
    if sl and sl.active and sl.carIdx > 0 and sl.carIdx < 64 and sl.advRes then
      local cIdx = sl.carIdx
      local aR = sl.advRes
      if physics.setWaterTemperature then
        local wt = aR.simWaterTempC
        if wt and wt > 30.0 and wt < 160.0 then
          pcall(physics.setWaterTemperature, cIdx, wt)
        end
      end
      if physics.setCarRestrictor then
        local rst = clamp((aR.engineRestrictorPct or 0) * 0.01, 0.0, 0.25)
        if rst > 0.001 then
          pcall(physics.setCarRestrictor, cIdx, rst)
          aiHadRestrictor[cIdx] = true
        elseif aiHadRestrictor[cIdx] then
          pcall(physics.setCarRestrictor, cIdx, 0.0)
          aiHadRestrictor[cIdx] = false
        end
      end
    end
  end
end

local function ensureCfdShm()
  if v4State.cfdProbeAttempted then
    return cfdShm.inRef ~= nil
  end
  v4State.cfdProbeAttempted = true
  if type(ac.writeMemoryMappedFile) ~= 'function' or type(ac.readMemoryMappedFile) ~= 'function' then
    return false
  end

  local okIn, inRef = pcall(ac.writeMemoryMappedFile, 'TrueWake_CFD_In', {
    ac.StructItem.explicit(1, 1),
    magic = ac.StructItem.uint32(),
    version = ac.StructItem.uint32(),
    heartbeat = ac.StructItem.double(),
    simTime = ac.StructItem.double(),
    activeCount = ac.StructItem.int32(),
    windX = ac.StructItem.float(),
    windZ = ac.StructItem.float(),
    airDensity = ac.StructItem.float(),
    cars = ac.StructItem.array(ac.StructItem.struct({
      carIdx = ac.StructItem.int32(),
      px = ac.StructItem.float(),
      py = ac.StructItem.float(),
      pz = ac.StructItem.float(),
      vx = ac.StructItem.float(),
      vy = ac.StructItem.float(),
      vz = ac.StructItem.float(),
      lookX = ac.StructItem.float(),
      lookZ = ac.StructItem.float(),
      width = ac.StructItem.float(),
      height = ac.StructItem.float(),
      length = ac.StructItem.float(),
      cl = ac.StructItem.float(),
      cd = ac.StructItem.float(),
      drs = ac.StructItem.float(),
    }), MAX_MULTI_SLOTS),
  }, false)

  local okOut, outRef = pcall(ac.readMemoryMappedFile, 'TrueWake_CFD_Out', {
    ac.StructItem.explicit(1, 1),
    magic = ac.StructItem.uint32(),
    version = ac.StructItem.uint32(),
    heartbeat = ac.StructItem.double(),
    solverFps = ac.StructItem.float(),
    gridRes = ac.StructItem.int32(),
    activeCount = ac.StructItem.int32(),
    forces = ac.StructItem.array(ac.StructItem.struct({
      carIdx = ac.StructItem.int32(),
      flLift = ac.StructItem.float(),
      frLift = ac.StructItem.float(),
      rlLift = ac.StructItem.float(),
      rrLift = ac.StructItem.float(),
      dragThrust = ac.StructItem.float(),
      latForce = ac.StructItem.float(),
      vorticity = ac.StructItem.float(),
      pressurePa = ac.StructItem.float(),
    }), MAX_MULTI_SLOTS),
  }, false)

  if okIn and inRef then
    cfdShm.inRef = inRef
  end
  if okOut and outRef then
    cfdShm.outRef = outRef
  end
  return cfdShm.inRef ~= nil
end

local function updateCfdSidecar(sim, simTime, multiCount, enabled)
  if not enabled or not ensureCfdShm() then
    v4State.sidecarActive = false
    v4State.sidecarFps = 0
    v4State.sidecarFLN = 0
    v4State.sidecarDragN = 0
    return
  end

  local now = os.clock()
  local inS = cfdShm.inRef
  if inS then
    inS.magic = cfdShm.magic
    inS.version = cfdShm.version
    inS.heartbeat = now
    inS.simTime = simTime
    inS.activeCount = multiCount
    inS.windX = 0
    inS.windZ = 0
    if type(ac.getWindSpeed) == 'function' and type(ac.getWindDirection) == 'function' then
      local ws = safeNum(ac.getWindSpeed()) / 3.6
      local wd = math.rad(safeNum(ac.getWindDirection()))
      inS.windX = math.sin(wd) * ws
      inS.windZ = math.cos(wd) * ws
    end
    local wake0 = multiSlots[0] and multiSlots[0].wakeRes or nil
    inS.airDensity = (wake0 and safeNum(wake0.airDensity) > 0.2) and safeNum(wake0.airDensity) or 1.225

    for s = 0, MAX_MULTI_SLOTS - 1 do
      local slotOut = inS.cars[s]
      local sl = multiSlots[s]
      if s < multiCount and sl and sl.active and sl.carIdx >= 0 then
        local c = ac.getCar(sl.carIdx)
        local m = carProfiles.getMetrics(sl.carIdx)
        if c and c.position and c.velocity and c.look then
          slotOut.carIdx = sl.carIdx
          slotOut.px = c.position.x
          slotOut.py = c.position.y
          slotOut.pz = c.position.z
          slotOut.vx = c.velocity.x
          slotOut.vy = c.velocity.y
          slotOut.vz = c.velocity.z
          slotOut.lookX = c.look.x
          slotOut.lookZ = c.look.z
          slotOut.width = m and m.width or 1.9
          slotOut.height = m and m.height or 1.1
          slotOut.length = m and m.length or 4.8
          slotOut.cl = (sl.wakeRes and sl.wakeRes.liveTotalCL) or 1.5
          slotOut.cd = (sl.wakeRes and sl.wakeRes.liveCD) or 0.9
          slotOut.drs = (c.drsPresent and c.drsActive) and 1.0 or 0.0
        else
          slotOut.carIdx = -1
        end
      else
        slotOut.carIdx = -1
      end
    end
  end

  local outS = cfdShm.outRef
  if outS and outS.magic == cfdShm.magic and outS.version == cfdShm.version then
    local hb = safeNum(outS.heartbeat)
    if hb ~= v4State.lastOutHb and hb > 0 then
      v4State.lastOutHb = hb
      v4State.lastOutClock = now
    end
    local alive = (v4State.lastOutClock > 0) and ((now - v4State.lastOutClock) < 0.75)
    v4State.sidecarActive = alive
    if alive then
      v4State.sidecarFps = safeNum(outS.solverFps)
      local outN = math.min(MAX_MULTI_SLOTS, math.max(0, outS.activeCount or 0))
      for s = 0, outN - 1 do
        local f = outS.forces[s]
        if f and f.carIdx >= 0 then
          for mSlot = 0, multiCount - 1 do
            local sl = multiSlots[mSlot]
            if sl and sl.active and sl.carIdx == f.carIdx then
              sl.sidecarDragN = safeNum(f.dragThrust)
              if multi and mSlot < MAX_MULTI_SLOTS then
                local blend = 0.15
                local sFL = clamp(safeNum(f.flLift), -MAX_FORCE_N, MAX_FORCE_N)
                local sFR = clamp(safeNum(f.frLift), -MAX_FORCE_N, MAX_FORCE_N)
                local sRL = clamp(safeNum(f.rlLift), -MAX_FORCE_N, MAX_FORCE_N)
                local sRR = clamp(safeNum(f.rrLift), -MAX_FORCE_N, MAX_FORCE_N)
                local sDr = clamp(sl.sidecarDragN, -MAX_FORCE_N, MAX_FORCE_N)
                multi.flLift[mSlot] = clamp(multi.flLift[mSlot] + (sFL - multi.flLift[mSlot]) * blend, -MAX_FORCE_N, MAX_FORCE_N)
                multi.frLift[mSlot] = clamp(multi.frLift[mSlot] + (sFR - multi.frLift[mSlot]) * blend, -MAX_FORCE_N, MAX_FORCE_N)
                multi.rlLift[mSlot] = clamp(multi.rlLift[mSlot] + (sRL - multi.rlLift[mSlot]) * blend, -MAX_FORCE_N, MAX_FORCE_N)
                multi.rrLift[mSlot] = clamp(multi.rrLift[mSlot] + (sRR - multi.rrLift[mSlot]) * blend, -MAX_FORCE_N, MAX_FORCE_N)
                multi.dragThrust[mSlot] = clamp(multi.dragThrust[mSlot] + (sDr - multi.dragThrust[mSlot]) * blend, -MAX_FORCE_N, MAX_FORCE_N)
              end
              if f.carIdx == PLAYER_CAR_INDEX then
                v4State.sidecarFLN = safeNum(f.flLift)
                v4State.sidecarDragN = sl.sidecarDragN
              end
              break
            end
          end
        end
      end
    else
      v4State.sidecarFps = 0
      v4State.sidecarFLN = 0
      v4State.sidecarDragN = 0
    end
  else
    v4State.sidecarActive = false
    v4State.sidecarFps = 0
    v4State.sidecarFLN = 0
    v4State.sidecarDragN = 0
  end
end

---Reset shared memory force outputs and live telemetry counters to zero.
local function zeroOutputs()
  aeroAdv.reset()
  resetThermalApis()
  if shared then
    shared.frontLift = 0
    shared.rearLift = 0
    shared.dragThrust = 0
    shared.buffetingX = 0
    shared.buffetingY = 0
    shared.frontLatForce = 0
    shared.rearLatForce = 0
  end
  if multi then
    multi.activeCount = 0
    multi.aiInjectEnabled = false
    multi.applyThermal = false
    multi.injectWheelHubs = false
    multi.aiInjectedCount = 0
    multi.playerRestrictor = 0.0
  end
  trailView.active = false
  trailView.carIdx = -1
  trailView.distM = 999.0
  telemetry.frontWashN = 0
  telemetry.rearWashN = 0
  telemetry.slipstreamN = 0
  telemetry.buffetingXN = 0
  telemetry.buffetingYN = 0
  telemetry.frontLatForceN = 0
  telemetry.rearLatForceN = 0
  telemetry.frontWashNorm = 0
  telemetry.floorWashNorm = 0
  telemetry.rearWashNorm = 0
  telemetry.slipstreamNorm = 0
  telemetry.frontLossPct = 0
  telemetry.floorLossPct = 0
  telemetry.rearLossPct = 0
  telemetry.slipGainPct = 0
  telemetry.wakeDeficitPct = 0
  telemetry.upwashAngleDeg = 0
  telemetry.turbulenceIntensity = 0
  telemetry.floorStallPct = 0
  telemetry.floorStalled = false
  telemetry.aeroYawDeg = 0
  telemetry.crosswindForceN = 0
  telemetry.drsLagFrac = 0
  telemetry.brakeDuctDragN = 0
  telemetry.wheelWakeDragN = 0
  telemetry.tireSquirtLossN = 0
  telemetry.emitterCL = 0
  telemetry.emitterCD = 0
  telemetry.emitterDRS = false
  telemetry.emitterSource = 'None'
  telemetry.closestCarIndex = -1
  telemetry.closestDist = 999.0
  telemetry.closestAge = 0
  telemetry.wakeLatOffsetM = 0
  telemetry.wakeVertOffsetM = 0
  telemetry.wakeLongProjM = 0
  telemetry.wakeNodeDistM = 999.0
  telemetry.wakeSlipRadiusM = 0
  telemetry.wakeWashRadiusM = 0
  telemetry.wakeGaussF = 0
  telemetry.wakeGaussM = 0
  telemetry.wakeGaussR = 0
  telemetry.wakeEmitterCount = 0
  telemetry.cmdFrontLiftN = 0
  telemetry.cmdRearLiftN = 0
  telemetry.cmdDragThrustN = 0
  telemetry.cmdFrontLatN = 0
  telemetry.cmdRearLatN = 0
  telemetry.injectActive = false
  telemetry.geFrontLiftN = 0
  telemetry.geRearLiftN = 0
  telemetry.geDragThrustN = 0
  telemetry.rakeMm = 0
  telemetry.frontRHVelMs = 0
  telemetry.rearRHVelMs = 0
  telemetry.yawFrontLiftN = 0
  telemetry.yawRearLiftN = 0
  telemetry.yawDragN = 0
  telemetry.crosswindFrontLatN = 0
  telemetry.crosswindRearLatN = 0
  telemetry.wakeFrontLatN = 0
  telemetry.wakeRearLatN = 0
  telemetry.drsLagRearLiftN = 0
  telemetry.drsLagDragThrustN = 0
  telemetry.brakeFrontLiftN = 0
  telemetry.aeroBalanceFrontPct = 0
  telemetry.throttlePct = 0
  telemetry.brakePct = 0
  telemetry.drivetrainPower = 0
  telemetry.slipstreamKw = 0
  telemetry.flNdSlip = 0
  telemetry.frNdSlip = 0
  telemetry.rlNdSlip = 0
  telemetry.rrNdSlip = 0
  telemetry.diffuserWashF = 0
  telemetry.diffuserWashM = 0
  telemetry.diffuserWashR = 0
  telemetry.wingWakeWashF = 0
  telemetry.wingWakeWashR = 0
  telemetry.diffuserUpwashDeg = 0
  telemetry.wingUpwashDeg = 0
  telemetry.diffuserPlumeHeightM = 0
  telemetry.emitDiffuserCL = 0
  telemetry.emitWingCL = 0
  telemetry.emitFrontRH = 0
  telemetry.emitRearRH = 0
  telemetry.emitRakeMm = 0
  telemetry.trailFrontWashN = 0
  telemetry.trailRearWashN = 0
  telemetry.trailSlipstreamN = 0
  telemetry.tyrePlumeWashF = 0
  telemetry.tyrePlumeWashM = 0
  telemetry.bowWaveRearLiftN = 0
  telemetry.bowWaveDragThrustN = 0
  telemetry.strouhalHz = 0
  telemetry.sprayDragN = 0
  telemetry.nativeAcSlipPct = 0
  telemetry.rawEpsQPct = 0
  telemetry.netEpsQPct = 0
  telemetry.nativeAcSlipN = 0
  telemetry.totalSlipstreamN = 0
  telemetry.totalSlipGainPct = 0
  telemetry.wakeBodyVertOffsetM = 0
  telemetry.rollDeg = 0
  telemetry.rollAsymLiftN = 0
  telemetry.kerbImpulseLossN = 0
  telemetry.frontFlapStallN = 0
  telemetry.beamWingStallN = 0
  telemetry.magnusFrontLiftN = 0
  telemetry.magnusRearLiftN = 0
  telemetry.radCoolDeficitPct = 0
  telemetry.engineRestrictorPct = 0
  telemetry.brakeFadePct = 0
  telemetry.ownRainDragN = 0
  telemetry.cmdFLLiftN = 0
  telemetry.cmdFRLiftN = 0
  telemetry.cmdRLLiftN = 0
  telemetry.cmdRRLiftN = 0
  telemetry.rlsSamples = 0
  telemetry.rlsConfidence = 0
  telemetry.lutActive = false
  telemetry.surfCLFW = 0
  telemetry.surfCLFloor = 0
  telemetry.surfCLDiff = 0
  telemetry.surfCLRW = 0
  telemetry.rlsScale = 1.0
  telemetry.rlsCacheLoaded = false
  telemetry.vpmActiveFils = 0
  telemetry.vpmVorticity = 0
  telemetry.brakeFadeForceN = 0
  telemetry.brakeFadeLatN = 0
  telemetry.tyreDirtyHeatC = 0
  telemetry.wallProximityPct = 0
  telemetry.wallDistL = 99.0
  telemetry.wallDistR = 99.0
  telemetry.plankWearMm = 0
  telemetry.aeroRollMomentNm = 0
  telemetry.aeroPitchMomentNm = 0
  telemetry.aeroYawMomentNm = 0
  telemetry.brakeTempL = 45
  telemetry.brakeTempR = 45
  telemetry.brakeFadeDiffPct = 0
  telemetry.windGustMs = 0
  telemetry.activeMultiSlots = 0
  telemetry.solveMs = 0
end

local function addAiCandidate(candCount, idx, distSq)
  local maxAi = MAX_MULTI_SLOTS - 1
  if candCount < maxAi then
    candCount = candCount + 1
    candIdx[candCount] = idx
    candDistSq[candCount] = distSq
  elseif distSq < candDistSq[maxAi] then
    candIdx[maxAi] = idx
    candDistSq[maxAi] = distSq
  else
    return candCount
  end
  local k = candCount
  while k > 1 and candDistSq[k] < candDistSq[k - 1] do
    local ti = candIdx[k - 1]
    local td = candDistSq[k - 1]
    candIdx[k - 1] = candIdx[k]
    candDistSq[k - 1] = candDistSq[k]
    candIdx[k] = ti
    candDistSq[k] = td
    k = k - 1
  end
  return candCount
end

local function solveMultiCarSlots(safeDt, simTime, sim, solved0, advRes0, vpmRes0, sysidRes0, combF0, combR0, combD0, combFLat0, combRLat0, allowInject, isCleanPhase)
  local pMetrics = carProfiles.getMetrics(PLAYER_CAR_INDEX)
  local s0 = multiSlots[0]
  s0.active = true
  s0.carIdx = PLAYER_CAR_INDEX
  s0.role = 'PLAYER'
  s0.wakeRes = solved0
  s0.advRes = advRes0
  s0.vpmRes = vpmRes0
  s0.sysidRes = sysidRes0
  s0.frontWashN = solved0.frontLift
  s0.rearWashN = solved0.rearLift
  s0.slipstreamN = solved0.dragThrust
  s0.cmdFrontLiftN = combF0
  s0.cmdRearLiftN = combR0
  s0.cmdDragThrustN = combD0

  if multi then
    local fl0 = (solved0.frontLeftLift or (solved0.frontLift * 0.5)) + advRes0.frontLeftLift
    local fr0 = (solved0.frontRightLift or (solved0.frontLift * 0.5)) + advRes0.frontRightLift
    local rl0 = (solved0.rearLeftLift or (solved0.rearLift * 0.5)) + advRes0.rearLeftLift
    local rr0 = (solved0.rearRightLift or (solved0.rearLift * 0.5)) + advRes0.rearRightLift
    multi.carIdx[0] = 0
    multi.frontAxleZ[0] = clamp(pMetrics.frontAxleZ, 0.4, 2.6)
    multi.rearAxleZ[0] = clamp(pMetrics.rearAxleZ, -2.6, -0.4)
    multi.halfTrackF[0] = clamp((pMetrics.frontTrackWidth or 1.6) * 0.5, 0.45, 1.15)
    multi.halfTrackR[0] = clamp((pMetrics.rearTrackWidth or 1.6) * 0.5, 0.45, 1.15)
    multi.flLift[0] = fl0
    multi.frLift[0] = fr0
    multi.rlLift[0] = rl0
    multi.rrLift[0] = rr0
    multi.dragThrust[0] = combD0
    multi.buffetingX[0] = solved0.buffetingX
    multi.buffetingY[0] = solved0.buffetingY
    multi.frontLat[0] = combFLat0
    multi.rearLat[0] = combRLat0
    multi.whMagnusF[0] = advRes0.magnusFrontLiftN or 0
    multi.whMagnusR[0] = advRes0.magnusRearLiftN or 0
    multi.whDragF[0] = advRes0.wheelDragF or 0
    multi.waterTemp[0] = advRes0.simWaterTempC
    multi.restrictor[0] = (advRes0.engineRestrictorPct or 0) * 0.01
  end

  for s = 1, MAX_MULTI_SLOTS - 1 do
    multiSlots[s].active = false
  end

  trailView.active = false
  trailView.carIdx = -1
  trailView.name = 'None'
  trailView.distM = 999.0
  trailView.frontWashN = 0
  trailView.rearWashN = 0
  trailView.slipstreamN = 0
  trailView.deficitPct = 0
  trailView.tyreWashF = 0
  trailView.waterTempC = 90.0

  telemetry.trailFrontWashN = 0
  telemetry.trailRearWashN = 0
  telemetry.trailSlipstreamN = 0

  local carsCount = (sim and sim.carsCount) or 0
  local multiCount = 1
  local car0 = ac.getCar(PLAYER_CAR_INDEX)
  local simRunning = autoSim.isActive()
  local leadIdx = simRunning and autoSim.getLeadCarIndex() or -1
  local trailIdx = simRunning and autoSim.getTrailCarIndex() or -1

  if (not abActive) and carsCount > 1 and car0 and car0.position then
    local p0 = car0.position
    local candCount = 0

    if simRunning and leadIdx >= 1 then
      local cLead = ac.getCar(leadIdx)
      if cLead and cLead.isConnected and cLead.isActive then
        candCount = addAiCandidate(candCount, leadIdx, -2.0)
      end
    end
    if simRunning and trailIdx >= 1 and trailIdx ~= leadIdx then
      local cTrail = ac.getCar(trailIdx)
      if cTrail and cTrail.isConnected and cTrail.isActive then
        candCount = addAiCandidate(candCount, trailIdx, -1.0)
      end
    end

    for i = 1, carsCount - 1 do
      if i ~= leadIdx and i ~= trailIdx then
        local c = ac.getCar(i)
        if c and c.isConnected and c.isActive and (not c.isInPit) and c.position then
          local dx = c.position.x - p0.x
          local dy = c.position.y - p0.y
          local dz = c.position.z - p0.z
          candCount = addAiCandidate(candCount, i, dx * dx + dy * dy + dz * dz)
        end
      end
    end

    local forcedTrailDist = 999.0
    for k = 1, candCount do
      local cIdx = candIdx[k]
      local slotIdx = multiCount
      if slotIdx >= MAX_MULTI_SLOTS then
        break
      end
      local aiCar = ac.getCar(cIdx)
      if aiCar then
        local wResS = wakeMath.solveForCar(cIdx, slotIdx, safeDt, simTime, solveSettings)
        local aiMetrics = carProfiles.getMetrics(cIdx)
        local sl = multiSlots[slotIdx]
        local vpmResS = nil
        if settings.useVpm and (not isCleanPhase) and (not abActive) then
          vpmResS = vpmSolver.solveForCar(cIdx, slotIdx, safeDt, simTime, solveSettings.wakeLengthSec)
        end
        local aResS = aeroAdv.solveForCar(cIdx, slotIdx, safeDt, aiCar, aiMetrics, wResS, advSettings, vpmResS, sl.sysidRes)
        local sysidS = aeroSysId.updateForCar(cIdx, slotIdx, simTime, aiCar, aiMetrics, wResS, aResS, (settings.useSysId ~= false) and settings.enabled)

        local cF = wResS.frontLift + aResS.frontLiftN
        local cR = wResS.rearLift + aResS.rearLiftN
        local cD = wResS.dragThrust + aResS.dragThrustN
        local cFLat = wResS.wakeFrontLatN + aResS.frontLatN
        local cRLat = wResS.wakeRearLatN + aResS.rearLatN
        local flS = (wResS.frontLeftLift or (wResS.frontLift * 0.5)) + aResS.frontLeftLift
        local frS = (wResS.frontRightLift or (wResS.frontLift * 0.5)) + aResS.frontRightLift
        local rlS = (wResS.rearLeftLift or (wResS.rearLift * 0.5)) + aResS.rearLeftLift
        local rrS = (wResS.rearRightLift or (wResS.rearLift * 0.5)) + aResS.rearRightLift

        sl.active = true
        sl.carIdx = cIdx
        if cIdx == leadIdx then
          sl.role = 'LEAD'
        elseif cIdx == trailIdx then
          sl.role = 'TRAIL'
        else
          sl.role = 'AI_NEAR'
        end
        sl.wakeRes = wResS
        sl.advRes = aResS
        sl.vpmRes = vpmResS
        sl.sysidRes = sysidS
        sl.frontWashN = wResS.frontLift
        sl.rearWashN = wResS.rearLift
        sl.slipstreamN = wResS.dragThrust
        sl.cmdFrontLiftN = cF
        sl.cmdRearLiftN = cR
        sl.cmdDragThrustN = cD

        if multi then
          multi.carIdx[slotIdx] = cIdx
          multi.frontAxleZ[slotIdx] = clamp(aiMetrics.frontAxleZ, 0.4, 2.6)
          multi.rearAxleZ[slotIdx] = clamp(aiMetrics.rearAxleZ, -2.6, -0.4)
          multi.halfTrackF[slotIdx] = clamp((aiMetrics.frontTrackWidth or 1.6) * 0.5, 0.45, 1.15)
          multi.halfTrackR[slotIdx] = clamp((aiMetrics.rearTrackWidth or 1.6) * 0.5, 0.45, 1.15)
          multi.flLift[slotIdx] = flS
          multi.frLift[slotIdx] = frS
          multi.rlLift[slotIdx] = rlS
          multi.rrLift[slotIdx] = rrS
          multi.dragThrust[slotIdx] = cD
          multi.buffetingX[slotIdx] = wResS.buffetingX
          multi.buffetingY[slotIdx] = wResS.buffetingY
          multi.frontLat[slotIdx] = cFLat
          multi.rearLat[slotIdx] = cRLat
          multi.whMagnusF[slotIdx] = aResS.magnusFrontLiftN or 0
          multi.whMagnusR[slotIdx] = aResS.magnusRearLiftN or 0
          multi.whDragF[slotIdx] = aResS.wheelDragF or 0
          multi.waterTemp[slotIdx] = aResS.simWaterTempC
          multi.restrictor[slotIdx] = (aResS.engineRestrictorPct or 0) * 0.01
        end

        if simRunning and cIdx == trailIdx then
          telemetry.trailFrontWashN = wResS.frontLift
          telemetry.trailRearWashN = wResS.rearLift
          telemetry.trailSlipstreamN = wResS.dragThrust
          forcedTrailDist = autoSim.getTrailGapM()
          trailView.active = true
          trailView.carIdx = cIdx
          trailView.name = carProfiles.getCarName(cIdx)
          trailView.distM = (wResS.closestCarIndex == 0) and wResS.closestDist or forcedTrailDist
          trailView.frontWashN = wResS.frontLift
          trailView.rearWashN = wResS.rearLift
          trailView.slipstreamN = wResS.dragThrust
          trailView.deficitPct = wResS.wakeDeficitPct
          trailView.tyreWashF = wResS.tyrePlumeWashF
          trailView.waterTempC = aResS.simWaterTempC
        elseif (not (simRunning and trailIdx >= 1)) and wResS.closestCarIndex == 0 and wResS.closestDist < trailView.distM then
          trailView.active = true
          trailView.carIdx = cIdx
          trailView.name = carProfiles.getCarName(cIdx)
          trailView.distM = wResS.closestDist
          trailView.frontWashN = wResS.frontLift
          trailView.rearWashN = wResS.rearLift
          trailView.slipstreamN = wResS.dragThrust
          trailView.deficitPct = wResS.wakeDeficitPct
          trailView.tyreWashF = wResS.tyrePlumeWashF
          trailView.waterTempC = aResS.simWaterTempC
        end

        multiCount = multiCount + 1
      end
    end
  end

  if multi then
    multi.carIdx[0] = 0
    multi.activeCount = multiCount
    multi.aiInjectEnabled = settings.enabled and allowInject and (settings.injectAiWake == true) and (not abActive)
    multi.applyThermal = settings.enabled and allowInject and (settings.activeThermal == true) and (not abActive)
    multi.injectWheelHubs = settings.enabled and allowInject and (settings.injectWheelHubs ~= false) and (not abActive)
    multi.playerWaterTemp = advRes0.simWaterTempC
    multi.playerRestrictor = (advRes0.engineRestrictorPct or 0) * 0.01
  end

  return multiCount
end

---@param sim ac.StateSim
---@param pCar ac.StateCar|nil
local function updateTrackContext(sim, pCar)
  if not pCar or not pCar.position then
    return
  end
  local trackLen = (sim and type(sim.trackLengthM) == 'number' and sim.trackLengthM > 50.0) and sim.trackLengthM or 5000.0
  local spline0 = (type(pCar.splinePosition) == 'number') and (pCar.splinePosition % 1.0) or 0.0
  trackCtx.distM = spline0 * trackLen
  trackCtx.elevM = pCar.position.y

  if ac and type(ac.getTrackSectorName) == 'function' then
    local sName = ac.getTrackSectorName(spline0)
    trackCtx.sector = (type(sName) == 'string' and sName ~= '') and sName or 'Main'
  else
    trackCtx.sector = 'Main'
  end

  if pCar.up and pCar.side then
    local bankSin = clamp(pCar.up.x * pCar.side.x + pCar.up.z * pCar.side.z, -0.95, 0.95)
    trackCtx.bankDeg = math.deg(math.asin(bankSin))
  else
    trackCtx.bankDeg = 0.0
  end

  if ac and type(ac.worldCoordinateToTrack) == 'function' then
    local tc = ac.worldCoordinateToTrack(pCar.position)
    trackCtx.latNorm = (tc and type(tc.x) == 'number') and clamp(tc.x, -2.0, 2.0) or 0.0
  else
    trackCtx.latNorm = 0.0
  end

  if ac and type(ac.getTrackUpcomingTurn) == 'function' then
    local ut = ac.getTrackUpcomingTurn(PLAYER_CAR_INDEX)
    trackCtx.upcomingTurnM = (ut and type(ut.x) == 'number') and math.max(0.0, ut.x) or 999.0
  else
    trackCtx.upcomingTurnM = 999.0
  end

  if ac and type(ac.trackProgressToWorldCoordinateTo) == 'function' then
    local ds = clamp(12.0 / trackLen, 0.0005, 0.01)
    ac.trackProgressToWorldCoordinateTo((spline0 - ds) % 1.0, trackCtx.pPrev, false)
    ac.trackProgressToWorldCoordinateTo(spline0, trackCtx.pCur, false)
    ac.trackProgressToWorldCoordinateTo((spline0 + ds) % 1.0, trackCtx.pNext, false)
    local t1x = trackCtx.pCur.x - trackCtx.pPrev.x
    local t1z = trackCtx.pCur.z - trackCtx.pPrev.z
    local t2x = trackCtx.pNext.x - trackCtx.pCur.x
    local t2z = trackCtx.pNext.z - trackCtx.pCur.z
    local l1 = math.sqrt(t1x * t1x + t1z * t1z)
    local l2 = math.sqrt(t2x * t2x + t2z * t2z)
    local dsHoriz = l1 + l2
    trackCtx.gradePct = clamp(((trackCtx.pNext.y - trackCtx.pPrev.y) / math.max(1.0, dsHoriz)) * 100.0, -35.0, 35.0)
    if l1 > 0.5 and l2 > 0.5 then
      local inv12 = 1.0 / (l1 * l2)
      local crossY = (t1x * t2z - t1z * t2x) * inv12
      local dotXZ = (t1x * t2x + t1z * t2z) * inv12
      local dTheta = math.atan2(crossY, dotXZ)
      local curv = dTheta / math.max(1.0, 0.5 * dsHoriz)
      trackCtx.curvInvM = curv
      local rad = (math.abs(curv) > 1e-4) and math.min(9999.0, 1.0 / math.abs(curv)) or 9999.0
      trackCtx.radiusM = rad
      if rad > 350.0 then
        trackCtx.zoneType = 'STRAIGHT'
      elseif rad > 110.0 then
        trackCtx.zoneType = 'FAST_CORNER'
      elseif rad > 45.0 then
        trackCtx.zoneType = 'MED_CORNER'
      else
        trackCtx.zoneType = 'HAIRPIN'
      end
    end
  end
end

---@param dt number
local function updateInternal(dt)
  local sim = ac.getSim()
  if not sim then
    return
  end

  local carsCount = sim.carsCount or 0
  local simTime = (sim.time or 0) * 0.001

  if (not sessionInitialized) or (carsCount ~= lastCarsCount) or (simTime < lastSimTime - 0.5) then
    sessionInitialized = true
    lastCarsCount = carsCount
    autoCheck.postConnectDone = false
    aeroAdv.reset()
    carProfiles.scanAllCars()
    wakeMath.init(carsCount)
    vpmSolver.init(carsCount)
    aeroSysId.reset()
    gpuFluid.reset()
    csvNextLogTime = 0
    inspectCurrentTrackCompat()
    tryStartPhysicsWorker()
    runAutoCheck()
  end
  lastSimTime = simTime

  local allowInject = settings.injectForces and true or false
  if autoSim.isActive() then
    allowInject = autoSim.isForceInjectionAllowed()
  end

  local now = os.clock()
  if shared then
    local playerMetrics = carProfiles.getMetrics(PLAYER_CAR_INDEX)
    shared.enabled = settings.enabled and true or false
    shared.injectForces = allowInject
    shared.frontAxleZ = playerMetrics.frontAxleZ
    shared.rearAxleZ = playerMetrics.rearAxleZ
    shared.heartbeat = now
  end

  if (not settings.enabled) or sim.isPaused or sim.isReplayActive then
    zeroOutputs()
    hasPrevSpeed = false
    longAccelMs2 = 0
    return
  end

  local safeDt = dt
  if safeDt <= 0 or safeDt > 0.1 then
    safeDt = 0.016
  end

  local tSolveStart = os.clock()

  solveSettings.enabled = settings.enabled and true or false
  solveSettings.downforceLossScale = clamp((settings.downforceLossPct or 100) * 0.01, 0, 2.0)
  solveSettings.slipstreamScale = clamp((settings.slipstreamGainPct or 100) * 0.01, 0, 2.0)
  solveSettings.buffetingScale = clamp((settings.buffetingPct or 100) * 0.01, 0, 2.0)
  solveSettings.wakeLengthSec = clamp(settings.wakeLength or 1.5, 0.5, 3.0)
  solveSettings.ghostActive = abActive and (abPhase == 'GHOST_WAKE')
  solveSettings.ghostGapM = clamp(settings.abGapMeters or 12.0, 6.0, 40.0)
  solveSettings.debiasNativeSlip = (settings.debiasNativeSlip ~= false)
  solveSettings.thermalRainScale = clamp((settings.thermalRainPct or 100) * 0.01, 0, 2.0)

  local solved
  if abActive then
    local phaseLen = clamp(settings.abPhaseSec or 5.0, 3.0, 10.0)
    local gapM = solveSettings.ghostGapM
    abPhaseTimer = abPhaseTimer + safeDt

    if abPhase == 'CLEAN_AIR' and abPhaseTimer >= phaseLen then
      if abCleanSamples > 0 then
        local inv = 1.0 / abCleanSamples
        abCleanSnapValid = true
        abCleanSnapSpeed = abCleanSumSpeed * inv
        abCleanSnapFrontLoad = abCleanSumFrontLoad * inv
        abCleanSnapRearLoad = abCleanSumRearLoad * inv
        abCleanSnapAccel = abCleanSumAccel * inv
      else
        abCleanSnapValid = false
      end
      resetAbWakeAccum()
      abPhase = 'GHOST_WAKE'
      abPhaseTimer = 0
      wakeMath.seedGhostTrail(simTime, gapM, PLAYER_CAR_INDEX)
    elseif abPhase == 'GHOST_WAKE' and abPhaseTimer >= phaseLen then
      if abCleanSnapValid and abWakeSamples > 0 then
        local invW = 1.0 / abWakeSamples
        local avgSpeedW = abWakeSumSpeed * invW
        local avgFrontLoadW = abWakeSumFrontLoad * invW
        local avgRearLoadW = abWakeSumRearLoad * invW
        abSummary.valid = true
        abSummary.avgSpeedClean = abCleanSnapSpeed
        abSummary.avgSpeedWake = avgSpeedW
        abSummary.expectedFrontDropN = abWakeSumFrontWash * invW
        abSummary.expectedRearDropN = abWakeSumRearWash * invW
        abSummary.measuredFrontLoadDeltaN = abCleanSnapFrontLoad - avgFrontLoadW
        abSummary.measuredRearLoadDeltaN = abCleanSnapRearLoad - avgRearLoadW
        abSummary.avgSlipN = abWakeSumSlip * invW
        abSummary.accelDeltaMs2 = (abWakeSumAccel * invW) - abCleanSnapAccel
      end
      abCycleCount = abCycleCount + 1
      resetAbCleanAccum()
      abPhase = 'CLEAN_AIR'
      abPhaseTimer = 0
      wakeMath.resetGhost()
    end

    if abPhase == 'GHOST_WAKE' then
      wakeMath.updateGhostBuffer(safeDt, simTime, solveSettings.wakeLengthSec, gapM, PLAYER_CAR_INDEX)
      solved = wakeMath.solveForPlayer(safeDt, simTime, solveSettings, PLAYER_CAR_INDEX)
    else
      solved = wakeMath.solveForPlayer(safeDt, simTime, solveSettings, PLAYER_CAR_INDEX)
      -- Guarantee 100% clean air baseline during Phase A
      solved.frontLift = 0
      solved.rearLift = 0
      solved.dragThrust = 0
      solved.buffetingX = 0
      solved.buffetingY = 0
      solved.wakeFrontLatN = 0
      solved.wakeRearLatN = 0
      solved.frontWashNorm = 0
      solved.floorWashNorm = 0
      solved.rearWashNorm = 0
      solved.slipstreamNorm = 0
      solved.frontLossPct = 0
      solved.floorLossPct = 0
      solved.rearLossPct = 0
      solved.slipGainPct = 0
      solved.wakeDeficitPct = 0
      solved.upwashAngleDeg = 0
      solved.turbulenceIntensity = 0
      solved.emitterCL = 0
      solved.emitterCD = 0
      solved.emitterDRS = false
      solved.emitterSource = 'None'
      solved.closestCarIndex = -1
      solved.closestDist = 999.0
      solved.closestAge = 0
      solved.wakeLatOffsetM = 0
      solved.wakeVertOffsetM = 0
      solved.wakeLongProjM = 0
      solved.wakeNodeDistM = 999.0
      solved.wakeSlipRadiusM = 0
      solved.wakeWashRadiusM = 0
      solved.wakeGaussF = 0
      solved.wakeGaussM = 0
      solved.wakeGaussR = 0
      solved.wakeEmitterCount = 0
      solved.diffuserWashF = 0
      solved.diffuserWashM = 0
      solved.diffuserWashR = 0
      solved.wingWakeWashF = 0
      solved.wingWakeWashR = 0
      solved.diffuserUpwashDeg = 0
      solved.wingUpwashDeg = 0
      solved.diffuserPlumeHeightM = 0
      solved.emitDiffuserCL = 0
      solved.emitWingCL = 0
      solved.emitFrontRH = 0
      solved.emitRearRH = 0
      solved.emitRakeMm = 0
      solved.tyrePlumeWashF = 0
      solved.tyrePlumeWashM = 0
      solved.bowWaveRearLiftN = 0
      solved.bowWaveDragThrustN = 0
      solved.strouhalHz = 0
      solved.sprayDragN = 0
      solved.nativeAcSlipPct = 0
    end
  else
    wakeMath.updateBuffers(safeDt, simTime, solveSettings.wakeLengthSec)
    if settings.useVpm then
      vpmSolver.update(safeDt, simTime, solveSettings.wakeLengthSec)
    end
    solved = wakeMath.solveForPlayer(safeDt, simTime, solveSettings, PLAYER_CAR_INDEX)
  end

  local speedMs = solved.playerSpeedKmh / 3.6
  advLiveAero.frontDownforceN = solved.liveFrontDFN
  advLiveAero.rearDownforceN = solved.liveRearDFN
  advLiveAero.dragN = solved.liveDragN
  advLiveAero.frontCL = solved.liveFrontCL
  advLiveAero.rearCL = solved.liveRearCL
  advLiveAero.totalCL = solved.liveTotalCL
  advLiveAero.cd = solved.liveCD
  advLiveAero.airDensity = solved.airDensity
  advLiveAero.q = 0.5 * solved.airDensity * speedMs * speedMs
  advLiveAero.drsActive = solved.drsActive
  advLiveAero.wingAngleDelta = solved.wingAngleDelta
  advLiveAero.frontRH = solved.frontRH
  advLiveAero.rearRH = solved.rearRH

  local isCleanPhase = (abActive and abPhase == 'CLEAN_AIR')
    or (autoSim.isActive() and autoSim.getPhase() == 'REAL_VANILLA')
  advSettings.enabled = settings.enabled and (not isCleanPhase)
  advSettings.groundEffectScale = clamp((settings.groundEffectPct or 100) * 0.01, 0, 2.0)
  advSettings.yawCrosswindScale = clamp((settings.yawCrosswindPct or 100) * 0.01, 0, 2.0)
  advSettings.wheelBrakeAeroScale = clamp((settings.wheelBrakeAeroPct or 100) * 0.01, 0, 2.0)
  advSettings.thermalRainScale = solveSettings.thermalRainScale
  advSettings.injectWheelHubs = (settings.injectWheelHubs ~= false)
  advSettings.physicalBrakeFade = (settings.physicalBrakeFade ~= false)

  local car0Obj = ac.getCar(PLAYER_CAR_INDEX)
  updateTrackContext(sim, car0Obj)
  local metrics0 = carProfiles.getMetrics(PLAYER_CAR_INDEX)
  local vpmRes0 = nil
  if settings.useVpm and (not isCleanPhase) and (not abActive) then
    vpmRes0 = vpmSolver.solveForCar(PLAYER_CAR_INDEX, 0, safeDt, simTime, solveSettings.wakeLengthSec)
  end

  local advRes = aeroAdv.solveForCar(
    PLAYER_CAR_INDEX,
    0,
    safeDt,
    car0Obj,
    metrics0,
    solved,
    advSettings,
    vpmRes0,
    multiSlots[0].sysidRes
  )
  local sysidRes0 = aeroSysId.updateForCar(
    PLAYER_CAR_INDEX,
    0,
    simTime,
    car0Obj,
    metrics0,
    solved,
    advRes,
    (settings.useSysId ~= false) and settings.enabled
  )

  local combFrontLift = solved.frontLift + advRes.frontLiftN
  local combRearLift = solved.rearLift + advRes.rearLiftN
  local combDragThrust = solved.dragThrust + advRes.dragThrustN
  local combFrontLat = solved.wakeFrontLatN + advRes.frontLatN
  local combRearLat = solved.wakeRearLatN + advRes.rearLatN
  local multiCount = solveMultiCarSlots(safeDt, simTime, sim, solved, advRes, vpmRes0, sysidRes0, combFrontLift, combRearLift, combDragThrust, combFrontLat, combRearLat, allowInject, isCleanPhase)
  pcall(updateCfdSidecar, sim, simTime, multiCount, (settings.useCfdSidecar ~= false) and settings.enabled and (not abActive))
  if (settings.useCfdSidecar ~= false) and settings.enabled and (not abActive) and (not v4State.sidecarActive) then
    local okBk, _, bFL, bDrag = pcall(bakedCfd.applyToMulti, multi, multiSlots, multiCount, carProfiles, aeroSysId, MAX_FORCE_N)
    if okBk then
      v4State.sidecarFLN = bFL or 0
      v4State.sidecarDragN = bDrag or 0
    end
  end
  local okGpu, gpuRes = pcall(gpuFluid.update, safeDt, multiSlots, multiCount, carProfiles, settings.enabled and (settings.useGpuFluid ~= false) and (not abActive))
  v4State.gpuActive = okGpu and (gpuRes == true) or false
  pcall(sensoryFx.update, safeDt, simTime, sim, car0Obj, solved, advRes, settings)
  applyThermalApis(multiCount, allowInject, advRes, simTime)
  lastSolveMs = (os.clock() - tSolveStart) * 1000.0
  if hasPrevSpeed then
    local rawAccel = clamp((speedMs - prevSpeedMs) / safeDt, -30.0, 30.0)
    local accelAlpha = 1.0 - math.exp(-safeDt * 8.0)
    longAccelMs2 = longAccelMs2 + (rawAccel - longAccelMs2) * accelAlpha
  else
    longAccelMs2 = 0
    hasPrevSpeed = true
  end
  prevSpeedMs = speedMs

  if abActive and solved.playerSpeedKmh >= AB_MIN_SPEED_KMH then
    if abPhase == 'CLEAN_AIR' then
      abCleanSamples = abCleanSamples + 1
      abCleanSumSpeed = abCleanSumSpeed + solved.playerSpeedKmh
      abCleanSumFrontLoad = abCleanSumFrontLoad + solved.frontTyreLoadN
      abCleanSumRearLoad = abCleanSumRearLoad + solved.rearTyreLoadN
      abCleanSumAccel = abCleanSumAccel + longAccelMs2
    elseif abPhase == 'GHOST_WAKE' then
      abWakeSamples = abWakeSamples + 1
      abWakeSumSpeed = abWakeSumSpeed + solved.playerSpeedKmh
      abWakeSumFrontLoad = abWakeSumFrontLoad + solved.frontTyreLoadN
      abWakeSumRearLoad = abWakeSumRearLoad + solved.rearTyreLoadN
      abWakeSumFrontWash = abWakeSumFrontWash + solved.frontLift
      abWakeSumRearWash = abWakeSumRearWash + solved.rearLift
      abWakeSumSlip = abWakeSumSlip + solved.dragThrust
      abWakeSumAccel = abWakeSumAccel + longAccelMs2
    end
  end

  if shared then
    shared.frontLift = combFrontLift
    shared.rearLift = combRearLift
    shared.dragThrust = combDragThrust
    shared.buffetingX = solved.buffetingX
    shared.buffetingY = solved.buffetingY
    shared.frontLatForce = combFrontLat
    shared.rearLatForce = combRearLat

    -- Tier-2 fallback: if 333 Hz worker was blocked by ac_background_pw, probe direct app physics.addForce
    if shared.physicsStatus == STATUS_WORKER_BLOCKED and physics and physics.allowed and physics.allowed() and physics.addForce then
      if not appDirectProbed then
        appDirectProbed = true
        local ok, err = pcall(physics.addForce, 0, appPosCG, true, appZeroVec, true)
        if ok then
          appDirectOk = true
          shared.physicsStatus = STATUS_ACTIVE_APP_DIRECT
          ac.log('[TrueWake] Direct app physics fallback active.')
        else
          appDirectOk = false
          shared.physicsStatus = STATUS_DISALLOWED
          ac.log('[TrueWake] Direct app physics probe failed: ' .. tostring(err))
        end
      elseif appDirectOk then
        shared.physicsStatus = STATUS_ACTIVE_APP_DIRECT
      end
    end

    if appDirectOk and shared.physicsStatus == STATUS_ACTIVE_APP_DIRECT and settings.enabled and allowInject then
      local fLift = clamp(combFrontLift, -MAX_FORCE_N, MAX_FORCE_N)
      local rLift = clamp(combRearLift, -MAX_FORCE_N, MAX_FORCE_N)
      local dThrust = clamp(combDragThrust, -MAX_FORCE_N, MAX_FORCE_N)
      local bufX = clamp(solved.buffetingX, -MAX_FORCE_N, MAX_FORCE_N)
      local bufY = clamp(solved.buffetingY, -MAX_FORCE_N, MAX_FORCE_N)
      local fLat = clamp(combFrontLat, -MAX_FORCE_N, MAX_FORCE_N)
      local rLat = clamp(combRearLat, -MAX_FORCE_N, MAX_FORCE_N)

      if fLift ~= 0 or rLift ~= 0 or dThrust ~= 0 or bufX ~= 0 or bufY ~= 0 or fLat ~= 0 or rLat ~= 0 then
        local playerMetrics = carProfiles.getMetrics(PLAYER_CAR_INDEX)
        appPosFront:set(0, 0, clamp(playerMetrics.frontAxleZ, 0.5, 2.5))
        appPosRear:set(0, 0, clamp(playerMetrics.rearAxleZ, -2.5, -0.5))
        local dtScale = clamp(safeDt / 0.003, 0.25, 12.0)

        appForceFront:set((fLat + bufX * 0.6) * dtScale, (fLift + bufY * 0.5) * dtScale, 0)
        appForceRear:set((rLat + bufX * 0.4) * dtScale, (rLift + bufY * 0.5) * dtScale, 0)
        appForceCG:set(0, 0, dThrust * dtScale)

        local ok, err = pcall(injectAppDirectForces)
        if not ok then
          appDirectOk = false
          shared.physicsStatus = STATUS_ERROR
          ac.log('[TrueWake] Direct app physics injection error: ' .. tostring(err))
        end
      end
    end
  end

  telemetry.frontWashN = solved.frontLift
  telemetry.rearWashN = solved.rearLift
  telemetry.slipstreamN = solved.dragThrust
  telemetry.buffetingXN = solved.buffetingX
  telemetry.buffetingYN = solved.buffetingY
  telemetry.frontLatForceN = advRes.frontLatN + solved.wakeFrontLatN
  telemetry.rearLatForceN = advRes.rearLatN + solved.wakeRearLatN
  telemetry.frontWashNorm = solved.frontWashNorm
  telemetry.floorWashNorm = solved.floorWashNorm
  telemetry.rearWashNorm = solved.rearWashNorm
  telemetry.slipstreamNorm = solved.slipstreamNorm
  telemetry.frontLossPct = solved.frontLossPct
  telemetry.floorLossPct = solved.floorLossPct
  telemetry.rearLossPct = solved.rearLossPct
  telemetry.slipGainPct = solved.slipGainPct
  telemetry.wakeDeficitPct = solved.wakeDeficitPct
  telemetry.upwashAngleDeg = solved.upwashAngleDeg
  telemetry.turbulenceIntensity = solved.turbulenceIntensity
  telemetry.floorStallPct = advRes.floorStallPct
  telemetry.floorStalled = advRes.floorStalled
  telemetry.frontRH = advRes.frontRH
  telemetry.rearRH = advRes.rearRH
  telemetry.aeroYawDeg = advRes.aeroYawDeg
  telemetry.crosswindForceN = advRes.crosswindForceN
  telemetry.drsLagFrac = advRes.drsLagFrac
  telemetry.brakeTempC = advRes.brakeTempC
  telemetry.brakeDuctDragN = advRes.brakeDuctDragN
  telemetry.wheelWakeDragN = advRes.wheelWakeDragN
  telemetry.tireSquirtLossN = advRes.tireSquirtLossN
  telemetry.emitterCL = solved.emitterCL
  telemetry.emitterCD = solved.emitterCD
  telemetry.emitterDRS = solved.emitterDRS
  telemetry.emitterSource = solved.emitterSource
  telemetry.liveFrontDFN = solved.liveFrontDFN
  telemetry.liveRearDFN = solved.liveRearDFN
  telemetry.liveDragN = solved.liveDragN
  telemetry.liveFrontCL = solved.liveFrontCL
  telemetry.liveRearCL = solved.liveRearCL
  telemetry.liveCD = solved.liveCD
  telemetry.airDensity = solved.airDensity
  telemetry.frontTyreLoadN = solved.frontTyreLoadN
  telemetry.rearTyreLoadN = solved.rearTyreLoadN
  telemetry.tyreAeroDeltaN = solved.tyreAeroDeltaN
  telemetry.aeroSource = solved.aeroSource
  telemetry.playerSpeedKmh = solved.playerSpeedKmh
  telemetry.closestCarIndex = solved.closestCarIndex
  telemetry.closestDist = solved.closestDist
  telemetry.closestAge = solved.closestAge
  telemetry.wakeLatOffsetM = solved.wakeLatOffsetM
  telemetry.wakeVertOffsetM = solved.wakeVertOffsetM
  telemetry.wakeLongProjM = solved.wakeLongProjM
  telemetry.wakeNodeDistM = solved.wakeNodeDistM
  telemetry.wakeSlipRadiusM = solved.wakeSlipRadiusM
  telemetry.wakeWashRadiusM = solved.wakeWashRadiusM
  telemetry.wakeGaussF = solved.wakeGaussF
  telemetry.wakeGaussM = solved.wakeGaussM
  telemetry.wakeGaussR = solved.wakeGaussR
  telemetry.wakeEmitterCount = solved.wakeEmitterCount
  telemetry.cmdFrontLiftN = combFrontLift
  telemetry.cmdRearLiftN = combRearLift
  telemetry.cmdDragThrustN = combDragThrust
  telemetry.cmdFrontLatN = combFrontLat
  telemetry.cmdRearLatN = combRearLat
  telemetry.injectActive = (settings.enabled and allowInject) and true or false
  telemetry.geFrontLiftN = advRes.geFrontLiftN
  telemetry.geRearLiftN = advRes.geRearLiftN
  telemetry.geDragThrustN = advRes.geDragThrustN
  telemetry.rakeMm = advRes.rakeMm
  telemetry.frontRHVelMs = advRes.frontRHVelMs
  telemetry.rearRHVelMs = advRes.rearRHVelMs
  telemetry.yawFrontLiftN = advRes.yawFrontLiftN
  telemetry.yawRearLiftN = advRes.yawRearLiftN
  telemetry.yawDragN = advRes.yawDragN
  telemetry.crosswindFrontLatN = advRes.crosswindFrontLatN
  telemetry.crosswindRearLatN = advRes.crosswindRearLatN
  telemetry.wakeFrontLatN = solved.wakeFrontLatN
  telemetry.wakeRearLatN = solved.wakeRearLatN
  telemetry.drsLagRearLiftN = advRes.drsLagRearLiftN
  telemetry.drsLagDragThrustN = advRes.drsLagDragThrustN
  telemetry.brakeFrontLiftN = advRes.brakeFrontLiftN
  telemetry.diffuserWashF = solved.diffuserWashF
  telemetry.diffuserWashM = solved.diffuserWashM
  telemetry.diffuserWashR = solved.diffuserWashR
  telemetry.wingWakeWashF = solved.wingWakeWashF
  telemetry.wingWakeWashR = solved.wingWakeWashR
  telemetry.diffuserUpwashDeg = solved.diffuserUpwashDeg
  telemetry.wingUpwashDeg = solved.wingUpwashDeg
  telemetry.diffuserPlumeHeightM = solved.diffuserPlumeHeightM
  telemetry.emitDiffuserCL = solved.emitDiffuserCL
  telemetry.emitWingCL = solved.emitWingCL
  telemetry.emitFrontRH = solved.emitFrontRH
  telemetry.emitRearRH = solved.emitRearRH
  telemetry.emitRakeMm = solved.emitRakeMm
  telemetry.tyrePlumeWashF = solved.tyrePlumeWashF or 0
  telemetry.tyrePlumeWashM = solved.tyrePlumeWashM or 0
  telemetry.bowWaveRearLiftN = solved.bowWaveRearLiftN or 0
  telemetry.bowWaveDragThrustN = solved.bowWaveDragThrustN or 0
  telemetry.strouhalHz = solved.strouhalHz or 0
  telemetry.sprayDragN = solved.sprayDragN or 0
  telemetry.nativeAcSlipPct = solved.nativeAcSlipPct or 0
  telemetry.baseAirDensity = solved.baseAirDensity or 1.225
  telemetry.rawEpsQPct = solved.rawEpsQPct or 0
  telemetry.netEpsQPct = solved.netEpsQPct or 0
  telemetry.nativeAcSlipN = solved.nativeAcSlipN or 0
  telemetry.totalSlipstreamN = solved.totalSlipstreamN or telemetry.slipstreamN
  telemetry.totalSlipGainPct = solved.totalSlipGainPct or telemetry.slipGainPct
  telemetry.wakeBodyVertOffsetM = solved.wakeBodyVertOffsetM or 0
  telemetry.rollDeg = advRes.rollDeg or 0
  telemetry.rollAsymLiftN = advRes.rollAsymLiftN or 0
  telemetry.kerbImpulseLossN = advRes.kerbImpulseLossN or 0
  telemetry.frontFlapStallN = advRes.frontFlapStallN or 0
  telemetry.beamWingStallN = advRes.beamWingStallN or 0
  telemetry.magnusFrontLiftN = advRes.magnusFrontLiftN or 0
  telemetry.magnusRearLiftN = advRes.magnusRearLiftN or 0
  telemetry.simWaterTempC = advRes.simWaterTempC or 90.0
  telemetry.radCoolDeficitPct = advRes.radCoolDeficitPct or 0
  telemetry.engineRestrictorPct = advRes.engineRestrictorPct or 0
  telemetry.brakeFadePct = advRes.brakeFadePct or 0
  telemetry.ownRainDragN = advRes.ownRainDragN or 0
  telemetry.cmdFLLiftN = (solved.frontLeftLift or (solved.frontLift * 0.5)) + (advRes.frontLeftLift or 0)
  telemetry.cmdFRLiftN = (solved.frontRightLift or (solved.frontLift * 0.5)) + (advRes.frontRightLift or 0)
  telemetry.cmdRLLiftN = (solved.rearLeftLift or (solved.rearLift * 0.5)) + (advRes.rearLeftLift or 0)
  telemetry.cmdRRLiftN = (solved.rearRightLift or (solved.rearLift * 0.5)) + (advRes.rearRightLift or 0)
  telemetry.rlsSamples = sysidRes0 and (sysidRes0.rlsSamples or 0) or 0
  telemetry.rlsConfidence = sysidRes0 and (sysidRes0.rlsConfidence or 0) or 0
  telemetry.lutActive = sysidRes0 and (sysidRes0.lutActive == true) or false
  telemetry.surfCLFW = sysidRes0 and (sysidRes0.lutCLFrontWing or 0) or 0
  telemetry.surfCLFloor = sysidRes0 and (sysidRes0.lutCLFloor or 0) or 0
  telemetry.surfCLDiff = sysidRes0 and (sysidRes0.lutCLDiffuser or 0) or 0
  telemetry.surfCLRW = sysidRes0 and (sysidRes0.lutCLRearWing or 0) or 0
  telemetry.rlsScale = sysidRes0 and (sysidRes0.rlsScale or 1.0) or 1.0
  telemetry.rlsCacheLoaded = sysidRes0 and (sysidRes0.cacheLoaded == true) or false
  telemetry.vpmActiveFils = vpmRes0 and (vpmRes0.activeFilaments or 0) or 0
  telemetry.vpmVorticity = vpmRes0 and (vpmRes0.vorticity or 0) or 0
  telemetry.brakeFadeForceN = advRes.brakeFadeForceN or 0
  telemetry.brakeFadeLatN = advRes.brakeFadeLatN or 0
  telemetry.tyreDirtyHeatC = advRes.tyreDirtyHeatC or 0
  telemetry.wallProximityPct = advRes.wallProximityPct or 0
  telemetry.wallDistL = advRes.wallDistL or 99.0
  telemetry.wallDistR = advRes.wallDistR or 99.0
  telemetry.plankWearMm = advRes.plankWearMm or 0
  do
    local hwF = (metrics0 and metrics0.frontTrackHalfW) or 0.78
    local hwR = (metrics0 and metrics0.rearTrackHalfW) or 0.78
    local fZ = (metrics0 and metrics0.frontAxleZ) or 1.60
    local rZ = (metrics0 and metrics0.rearAxleZ) or -1.80
    telemetry.aeroRollMomentNm = (telemetry.cmdFRLiftN - telemetry.cmdFLLiftN) * hwF + (telemetry.cmdRRLiftN - telemetry.cmdRLLiftN) * hwR
    telemetry.aeroPitchMomentNm = -(combFrontLift * fZ + combRearLift * rZ)
    telemetry.aeroYawMomentNm = (combFrontLat * fZ + combRearLat * rZ)
  end
  telemetry.brakeTempL = advRes.brakeTempL or telemetry.brakeTempC
  telemetry.brakeTempR = advRes.brakeTempR or telemetry.brakeTempC
  telemetry.brakeFadeDiffPct = advRes.brakeFadeDiffPct or 0
  telemetry.windGustMs = advRes.windGustMs or 0
  telemetry.activeMultiSlots = multiCount
  telemetry.solveMs = lastSolveMs

  loggerCtx.trackId = trackId
  loggerCtx.trackCtx = trackCtx
  loggerCtx.abPhase = abPhase
  loggerCtx.longAccelMs2 = longAccelMs2
  loggerCtx.statusCode = shared and shared.physicsStatus or STATUS_STANDBY
  loggerCtx.advRes = advRes
  loggerCtx.wakeRes = solved
  loggerCtx.vpmRes = vpmRes0
  loggerCtx.sysidRes = sysidRes0
  loggerCtx.multiCount = multiCount
  loggerCtx.engineLife = (car0Obj and safeNum(car0Obj.engineLifeLeft) > 0) and safeNum(car0Obj.engineLifeLeft) or 1000.0
  loggerCtx.gpuFluidActive = v4State.gpuActive
  loggerCtx.sidecarActive = v4State.sidecarActive
  loggerCtx.sidecarFps = v4State.sidecarFps
  loggerCtx.sidecarFLN = v4State.sidecarFLN
  loggerCtx.sidecarDragN = v4State.sidecarDragN
  loggerCtx.logTargetHz = settings.logRateHz or 0
  loggerCtx.workerTickUs = (multi and safeNum(multi.workerTickUs)) or 0
  loggerCtx.solveMs = lastSolveMs

  local effF = math.max(0, solved.liveFrontDFN - (allowInject and combFrontLift or 0))
  local effR = math.max(0, solved.liveRearDFN - (allowInject and combRearLift or 0))
  telemetry.aeroBalanceFrontPct = ((effF + effR) > 10) and (100.0 * effF / (effF + effR)) or 0

  local pCar = ac.getCar(PLAYER_CAR_INDEX)
  telemetry.throttlePct = (pCar and safeNum(pCar.gas) * 100.0) or 0
  telemetry.brakePct = (pCar and safeNum(pCar.brake) * 100.0) or 0
  telemetry.drivetrainPower = (pCar and safeNum(pCar.drivetrainPower)) or 0
  telemetry.slipstreamKw = (solved.dragThrust * speedMs) * 0.001
  if pCar and pCar.wheels then
    telemetry.flNdSlip = pCar.wheels[0] and safeNum(pCar.wheels[0].ndSlip) or 0
    telemetry.frNdSlip = pCar.wheels[1] and safeNum(pCar.wheels[1].ndSlip) or 0
    telemetry.rlNdSlip = pCar.wheels[2] and safeNum(pCar.wheels[2].ndSlip) or 0
    telemetry.rrNdSlip = pCar.wheels[3] and safeNum(pCar.wheels[3].ndSlip) or 0
  else
    telemetry.flNdSlip = 0
    telemetry.frNdSlip = 0
    telemetry.rlNdSlip = 0
    telemetry.rrNdSlip = 0
  end

  if not autoCheck.postConnectDone and simTime > 1.5 then
    autoCheck.postConnectDone = true
    runAutoCheck()
  end

  if settings.autoRecordCsv and (not telemetryLogger.isRecording()) and telemetry.playerSpeedKmh > 10.0 then
    startCsvRecording()
  end

  if autoSim.isActive() then
    local simStatus = autoSim.update(safeDt, sim, carProfiles, telemetry, settings)
    if autoSim.consumeJustTeleported() then
      wakeMath.reset()
      aeroAdv.reset()
      vpmSolver.reset()
      aeroSysId.reset()
    end
    if simStatus == 'FINISHED' and simAutoStartedCsv then
      simAutoStartedCsv = false
      if telemetryLogger.isRecording() then
        telemetryLogger.writeTick(simTime, loggerCtx)
      end
      stopCsvRecording()
    end
  end

  if telemetryLogger.isRecording() and simTime >= csvNextLogTime then
    local hz = settings.logRateHz or 0
    local interval = (hz > 0) and (1.0 / hz) or 0.0
    csvNextLogTime = simTime + interval
    telemetryLogger.writeTick(simTime, loggerCtx)
  end
end

---@param dt number
function script.update(dt)
  local ok, err = pcall(updateInternal, dt)
  if ok then
    runtimeState.lastError = ''
  else
    local msg = tostring(err or 'Unknown update error')
    runtimeState.lastError = msg
    if runtimeState.lastLoggedErr ~= msg then
      runtimeState.lastLoggedErr = msg
      ac.log('[TrueWake ERROR] script.update failed: ' .. msg)
    end
  end
end

function script.onStop()
  pcall(aeroSysId.saveAllDirty)
  sensoryFx.dispose()
  resetThermalApis()
  stopRealSim()
  stopAbTest()
  stopCsvRecording()
  if type(ac.disposeMemoryMappedFile) == 'function' then
    if cfdShm.inRef then
      pcall(ac.disposeMemoryMappedFile, cfdShm.inRef)
      cfdShm.inRef = nil
    end
    if cfdShm.outRef then
      pcall(ac.disposeMemoryMappedFile, cfdShm.outRef)
      cfdShm.outRef = nil
    end
  end
end

---Resolve human-readable status label and badge color for physics force injection.
---@return string label
---@return rgbm color
local function getInjectionStatus()
  if not settings.enabled then
    return 'Disabled (100% Vanilla Physics)', colMuted
  end

  if not settings.injectForces or (autoSim.isActive() and not autoSim.isForceInjectionAllowed()) then
    return 'Read-Only Telemetry (Injection Paused)', colInfo
  end

  local now = os.clock()
  local bridgeAlive = shared and shared.bridgeConnected and (now - shared.bridgeHeartbeat <= BRIDGE_TIMEOUT_SEC)
  local workerAlive = shared and shared.workerConnected and (now - shared.workerHeartbeat <= BRIDGE_TIMEOUT_SEC)

  if not shared or (not bridgeAlive and not workerAlive and shared.physicsStatus ~= STATUS_ACTIVE_APP_DIRECT) then
    if shared and shared.physicsStatus == STATUS_DISALLOWED then
      return 'Read-Only Telemetry (Physics Restricted)', colWarn
    elseif shared and shared.physicsStatus == STATUS_WORKER_BLOCKED then
      return 'Read-Only Telemetry (Worker Blocked)', colWarn
    end
    return 'Read-Only Telemetry (Standby)', colWarn
  end

  local status = shared.physicsStatus
  if status == STATUS_ACTIVE_WORKER then
    return 'Active (333 Hz Physics Worker)', colActive
  elseif status == STATUS_ACTIVE_APP_DIRECT then
    return 'Active (App Physics Injection)', colActive
  elseif status == STATUS_ACTIVE_CAR_BRIDGE then
    return 'Active (333 Hz Car Bridge)', colActive
  elseif status == STATUS_EXTENDED_REQUIRED then
    return 'Read-Only Telemetry (Extended Physics Required)', colWarn
  elseif status == STATUS_WORKER_BLOCKED then
    return 'Read-Only Telemetry (Worker Blocked)', colWarn
  elseif status == STATUS_DISALLOWED then
    return 'Read-Only Telemetry (Physics Restricted)', colWarn
  elseif status == STATUS_ERROR then
    return 'Read-Only Telemetry (Bridge Fault)', colError
  end

  return 'Read-Only Telemetry (Standby)', colWarn
end

---@param dt number
function script.windowMain(dt)
  local statusText, statusColor = getInjectionStatus()
  local playerProfile = carProfiles.getProfile(PLAYER_CAR_INDEX)
  local playerMetrics = carProfiles.getMetrics(PLAYER_CAR_INDEX)
  local playerName = carProfiles.getCarName(PLAYER_CAR_INDEX)
  local curTab = v4State.uiTab or 1

  ui.header('TrueWake Aerodynamics')

  if runtimeState.lastError ~= '' then
    ui.textColored('Runtime Error: ' .. runtimeState.lastError, colError)
  end

  if ui.checkbox('Enable TrueWake Dirty Air & Slipstream', settings.enabled) then
    settings.enabled = not settings.enabled
    if not settings.enabled then
      if autoSim.isActive() then
        stopRealSim()
      end
      if abActive then
        stopAbTest()
      end
      zeroOutputs()
    end
  end

  ui.text('Physics Status: ')
  ui.sameLine(0, 4)
  ui.textColored(statusText, statusColor)
  if not trackAllowsApps then
    if ui.button(string.format('Enable Physics on This Track (%s)', trackId)) then
      enableCurrentTrackPhysics()
    end
    if ui.itemHovered() then
      ui.setTooltip('Safely appends [_SCRIPTING_PHYSICS] ALLOW_APPS=1 to this track\'s extension/ext_config.ini (reversible; restart session once to apply).')
    end
  elseif shared and shared.physicsStatus == STATUS_DISALLOWED and settings.enabled and settings.injectForces then
    ui.textColored('  Track config updated - restart session once to activate 333 Hz physics.', colActive)
  end
  if trackHasTrueWakeBlock then
    if not trackAllowsApps then
      ui.sameLine(0, 8)
    end
    if ui.button('Revert Track') then
      revertCurrentTrackPhysics()
    end
    if ui.itemHovered() then
      ui.setTooltip('Removes only TrueWake\'s block from this track\'s extension/ext_config.ini.')
    end
  end
  if trackActionMsg ~= '' then
    ui.textColored('  ' .. trackActionMsg, trackActionIsError and colError or colActive)
  end

  ui.textColored(string.format('Player: %s [%s]', playerName, playerProfile.label), colMuted)

  -- Zero-GC 4-tab selector bar
  ui.pushStyleColor(ui.StyleColor.Button, curTab == 1 and v4State.colTabActive or v4State.colTabIdle)
  if ui.button('Live##twTab1') then curTab = 1 end
  ui.popStyleColor()
  ui.sameLine(0, 6)

  ui.pushStyleColor(ui.StyleColor.Button, curTab == 2 and v4State.colTabActive or v4State.colTabIdle)
  if ui.button('Tuning##twTab2') then curTab = 2 end
  ui.popStyleColor()
  ui.sameLine(0, 6)

  ui.pushStyleColor(ui.StyleColor.Button, curTab == 3 and v4State.colTabActive or v4State.colTabIdle)
  if ui.button('Visuals & Car##twTab3') then curTab = 3 end
  ui.popStyleColor()
  ui.sameLine(0, 6)

  local busyTests = autoSim.isActive() or abActive or telemetryLogger.isRecording()
  ui.pushStyleColor(ui.StyleColor.Button, curTab == 4 and v4State.colTabActive or v4State.colTabIdle)
  if ui.button(busyTests and 'Tests & Logs *##twTab4' or 'Tests & Logs##twTab4') then curTab = 4 end
  ui.popStyleColor()
  v4State.uiTab = curTab

  ui.separator()

  if curTab == 1 then
    -- TAB 1: LIVE TELEMETRY HUD
    ui.header('Live Wake & CFD Aero Telemetry')

    ui.text(string.format('Front Wash:  %7.1f N  (-%.1f%% DF)', telemetry.frontWashN, telemetry.frontLossPct))
    ui.pushStyleColor(ui.StyleColor.PlotHistogram, colBarFront)
    ui.progressBar(telemetry.frontWashNorm, barSize, ' ')
    ui.popStyleColor()

    ui.text(string.format('Floor Wash:  %7.1f%%  (Venturi Seal Loss)', telemetry.floorLossPct))
    ui.pushStyleColor(ui.StyleColor.PlotHistogram, colBarFront)
    ui.progressBar(telemetry.floorWashNorm, barSize, ' ')
    ui.popStyleColor()

    ui.text(string.format('Rear Wash:   %7.1f N  (-%.1f%% DF)', telemetry.rearWashN, telemetry.rearLossPct))
    ui.pushStyleColor(ui.StyleColor.PlotHistogram, colBarRear)
    ui.progressBar(telemetry.rearWashNorm, barSize, ' ')
    ui.popStyleColor()

    ui.text(string.format('Slipstream:  %7.1f N  (-%.1f%% Drag | TW %+.0fN, AC +%.0fN)',
      telemetry.totalSlipstreamN, telemetry.totalSlipGainPct, telemetry.slipstreamN, telemetry.nativeAcSlipN))
    ui.pushStyleColor(ui.StyleColor.PlotHistogram, colBarSlip)
    ui.progressBar(clamp(telemetry.totalSlipGainPct / 28.0, 0, 1.0), barSize, ' ')
    ui.popStyleColor()

    ui.text(string.format('Wake Deficit: %.1f%% | Upwash: %+.2f deg | TI: %.0f%%',
      telemetry.wakeDeficitPct, telemetry.upwashAngleDeg, telemetry.turbulenceIntensity))
    ui.text(string.format('Buffeting X/Y: %+.0f / %+.0f N | Lat F/R: %+.0f / %+.0f N',
      telemetry.buffetingXN, telemetry.buffetingYN, telemetry.frontLatForceN, telemetry.rearLatForceN))
    ui.textColored(string.format('Floor Stall: %.0f%%%s | RH F/R: %.1f / %.1f mm | Yaw: %+.1f deg (%.0f N)',
      telemetry.floorStallPct, telemetry.floorStalled and ' [STALL]' or '',
      telemetry.frontRH * 1000.0, telemetry.rearRH * 1000.0,
      telemetry.aeroYawDeg, telemetry.crosswindForceN), telemetry.floorStalled and colError or colMuted)
    ui.textColored(string.format('DRS Lag: %.0f%% | Brake: %.0f C (%.0f N) | Wheel: %.0f N | Squirt: %.0f N',
      telemetry.drsLagFrac * 100.0, telemetry.brakeTempC, telemetry.brakeDuctDragN,
      telemetry.wheelWakeDragN, telemetry.tireSquirtLossN), colMuted)

    if telemetry.closestCarIndex == wakeMath.GHOST_INDEX then
      ui.textColored(
        string.format('Emitter: Ghost Bench (CL %.2f, CD %.2f) | %.1fm | %.2fs',
          telemetry.emitterCL, telemetry.emitterCD, telemetry.closestDist, telemetry.closestAge),
        colWarn
      )
    elseif telemetry.closestCarIndex >= 0 then
      local srcName = carProfiles.getCarName(telemetry.closestCarIndex)
      ui.textColored(
        string.format('Emitter: %s | CL %.2f CD %.2f%s | %.1fm | Lat %+.2fm (R %.2fm)',
          srcName, telemetry.emitterCL, telemetry.emitterCD, telemetry.emitterDRS and ' [DRS]' or '',
          telemetry.closestDist, telemetry.wakeLatOffsetM, telemetry.wakeWashRadiusM),
        colWarn
      )
    else
      ui.textColored('Emitter: Clean Air', colActive)
    end

    ui.textColored(
      string.format('Track: %s | %s (R %.0fm) | Elev %.1fm | Grade %+.1f%% | Bank %+.1f deg',
        trackCtx.sector, trackCtx.zoneType, trackCtx.radiusM, trackCtx.elevM, trackCtx.gradePct, trackCtx.bankDeg),
      colMuted
    )

    if trailView.active then
      ui.textColored(
        string.format('Behind You: %s | %.1fm | Wash F %.0f / R %.0f N | Slip %+.0f N (Def %.0f%% | Tyre %.0f%% | %.0fC)',
          trailView.name, trailView.distM, trailView.frontWashN, trailView.rearWashN, trailView.slipstreamN,
          trailView.deficitPct, trailView.tyreWashF * 100.0, trailView.waterTempC),
        colInfo
      )
    else
      ui.textColored('Behind You: Clear Track (No AI inside your wake)', colMuted)
    end

    local aiProbeStr = 'Standby'
    if multi then
      if multi.aiProbeDone then
        aiProbeStr = multi.aiProbeOk and 'OK' or 'Blocked'
      end
    end
    ui.textColored(
      string.format('AI Pack: %d slots | Worker Injected: %d (%s) | Solve: %.2fms | Worker: %.0fus | Lua: %.0fKB',
        loggerCtx.multiCount,
        multi and multi.aiInjectedCount or 0,
        aiProbeStr,
        telemetry.solveMs,
        multi and multi.workerTickUs or 0,
        collectgarbage('count')),
      colMuted
    )

    if (settings.showGpuHeatmap and settings.useGpuFluid) or settings.showWakeRadar then
      if settings.showGpuHeatmap and settings.useGpuFluid then
        gpuFluid.drawUiHeatmap(140)
        if settings.showWakeRadar and ui.sameLine then
          ui.sameLine(0, 10)
        end
      end
      if settings.showWakeRadar then
        sensoryFx.drawWakeRadar(multiSlots, loggerCtx.multiCount, loggerCtx.advRes, 140)
      end
    end

    if ui.checkbox('Show Detailed Force & Tyre Breakdown', settings.showAdvancedTelemetry) then
      settings.showAdvancedTelemetry = not settings.showAdvancedTelemetry
    end
    if settings.showAdvancedTelemetry then
      ui.textColored(string.format('Aero Bal: %.1f%% F | Rake: %.1f mm | dRH/dt: %+.0f / %+.0f mm/s',
        telemetry.aeroBalanceFrontPct, telemetry.rakeMm,
        telemetry.frontRHVelMs * 1000.0, telemetry.rearRHVelMs * 1000.0), colInfo)
      ui.textColored(string.format('Lift (F/R N): Wake %.0f/%.0f | GE %+.0f/%+.0f | Yaw %.0f/%.0f | DRS/Sq %.0f/%.0f',
        telemetry.frontWashN, telemetry.rearWashN,
        telemetry.geFrontLiftN, telemetry.geRearLiftN,
        telemetry.yawFrontLiftN, telemetry.yawRearLiftN,
        telemetry.drsLagRearLiftN, telemetry.tireSquirtLossN), colMuted)
      ui.textColored(string.format('Drag (N): Slip %+.0f | Yaw -%.0f | Duct -%.0f | Wheel -%.0f | Net %+.0f',
        telemetry.slipstreamN, telemetry.yawDragN, telemetry.brakeDuctDragN,
        telemetry.wheelWakeDragN, telemetry.cmdDragThrustN), colMuted)
      ui.textColored(string.format('Effort: Thr %.0f%% | Brk %.0f%% | Pwr %.0f | Slip Saved %.1f kW',
        telemetry.throttlePct, telemetry.brakePct, telemetry.drivetrainPower, telemetry.slipstreamKw), colMuted)
      ui.textColored(string.format('Tyre Sat (ndSlip): FL %.2f FR %.2f | RL %.2f RR %.2f',
        telemetry.flNdSlip, telemetry.frNdSlip, telemetry.rlNdSlip, telemetry.rrNdSlip), colMuted)
      ui.textColored(string.format('Emit Split: Diff %.2f / Wing %.2f CL (Rake %.0fmm) | Plume H: %.2fm | Up D/W: %+.1f/%+.1f deg',
        telemetry.emitDiffuserCL, telemetry.emitWingCL, telemetry.emitRakeMm,
        telemetry.diffuserPlumeHeightM, telemetry.diffuserUpwashDeg, telemetry.wingUpwashDeg), colMuted)
      ui.textColored(string.format('Tyre Plume F/M: %.1f%%/%.1f%% | Strouhal: %.1f Hz | Native Slip: %.1f%% | Bow R %+.0f D %+.0fN',
        telemetry.tyrePlumeWashF * 100.0, telemetry.tyrePlumeWashM * 100.0,
        telemetry.strouhalHz, telemetry.nativeAcSlipPct,
        telemetry.bowWaveRearLiftN, telemetry.bowWaveDragThrustN), colMuted)
      ui.textColored(string.format('Roll: %+.1f deg (%+.0fN) | Kerb: %.0fN | Flap/Beam: %.0f/%.0fN | Magnus F/R: %.0f/%.0fN',
        telemetry.rollDeg, telemetry.rollAsymLiftN, telemetry.kerbImpulseLossN,
        telemetry.frontFlapStallN, telemetry.beamWingStallN,
        telemetry.magnusFrontLiftN, telemetry.magnusRearLiftN), colMuted)
      ui.textColored(string.format('Thermal/Wet: Water %.1fC (Def %.0f%% Derate %.1f%%) | Fade %.1f%% | Rain/Spray %.0f/%.0fN',
        telemetry.simWaterTempC, telemetry.radCoolDeficitPct, telemetry.engineRestrictorPct,
        telemetry.brakeFadePct, telemetry.ownRainDragN, telemetry.sprayDragN), colMuted)
      ui.textColored(string.format('6-DOF Corners (N): FL %+.0f FR %+.0f | RL %+.0f RR %+.0f | M(R/P/Y): %+.0f/%+.0f/%+.0f Nm',
        telemetry.cmdFLLiftN, telemetry.cmdFRLiftN, telemetry.cmdRLLiftN, telemetry.cmdRRLiftN,
        telemetry.aeroRollMomentNm, telemetry.aeroPitchMomentNm, telemetry.aeroYawMomentNm), colInfo)
      ui.textColored(string.format('VPM: %d fils (vort %.2f) | SysID: %s %d samp (%.0f%%) | Wall L/R %.1f/%.1fm (%.0f%%)',
        telemetry.vpmActiveFils, telemetry.vpmVorticity,
        telemetry.lutActive and 'LUT+' or 'RLS', telemetry.rlsSamples, telemetry.rlsConfidence * 100.0,
        telemetry.wallDistL, telemetry.wallDistR, telemetry.wallProximityPct), colMuted)
      ui.textColored(string.format('Wind-Tunnel Surfaces (CL*A): FW %.2f | Floor %.2f | Diff %.2f | RW %.2f (RLS x%.2f%s)',
        telemetry.surfCLFW, telemetry.surfCLFloor, telemetry.surfCLDiff, telemetry.surfCLRW,
        telemetry.rlsScale, telemetry.rlsCacheLoaded and ' Cached' or ''), colInfo)
      ui.textColored(string.format('Plank Wear: %.2f mm | Fade: %.0f N (L/R %.0f/%.0fC %+.1f%%) | Gust: %+.1fm/s | GPU: %s',
        telemetry.plankWearMm, telemetry.brakeFadeForceN,
        telemetry.brakeTempL, telemetry.brakeTempR, telemetry.brakeFadeDiffPct,
        telemetry.windGustMs, v4State.gpuActive and 'ON' or 'OFF'), colMuted)
    end

  elseif curTab == 2 then
    -- TAB 2: TUNING PRESETS, MULTIPLIERS & MODULES
    ui.header('Quick Feel Presets')
    if ui.button('Realistic (100%)') then
      settings.downforceLossPct = 100
      settings.slipstreamGainPct = 100
      settings.buffetingPct = 100
      settings.groundEffectPct = 100
      settings.yawCrosswindPct = 100
      settings.wheelBrakeAeroPct = 100
      settings.thermalRainPct = 100
      settings.wakeLength = 1.5
    end
    ui.sameLine(0, 6)
    if ui.button('Mild (65%)') then
      settings.downforceLossPct = 65
      settings.slipstreamGainPct = 65
      settings.buffetingPct = 65
      settings.groundEffectPct = 65
      settings.yawCrosswindPct = 65
      settings.wheelBrakeAeroPct = 65
      settings.thermalRainPct = 65
      settings.wakeLength = 1.3
    end
    ui.sameLine(0, 6)
    if ui.button('Strong (135%)') then
      settings.downforceLossPct = 135
      settings.slipstreamGainPct = 135
      settings.buffetingPct = 135
      settings.groundEffectPct = 135
      settings.yawCrosswindPct = 135
      settings.wheelBrakeAeroPct = 135
      settings.thermalRainPct = 135
      settings.wakeLength = 1.8
    end
    ui.sameLine(0, 6)
    if ui.button('Reset Defaults') then
      settings.enabled = DEFAULTS.enabled
      settings.injectForces = DEFAULTS.injectForces
      settings.injectAiWake = DEFAULTS.injectAiWake
      settings.activeThermal = DEFAULTS.activeThermal
      settings.debiasNativeSlip = DEFAULTS.debiasNativeSlip
      settings.useVpm = DEFAULTS.useVpm
      settings.useSysId = DEFAULTS.useSysId
      settings.injectWheelHubs = DEFAULTS.injectWheelHubs
      settings.physicalBrakeFade = DEFAULTS.physicalBrakeFade
      settings.activeTyreThermal = DEFAULTS.activeTyreThermal
      settings.useGpuFluid = DEFAULTS.useGpuFluid
      settings.showGpuHeatmap = DEFAULTS.showGpuHeatmap
      settings.useCfdSidecar = DEFAULTS.useCfdSidecar
      settings.sensoryAudio = DEFAULTS.sensoryAudio
      settings.sensoryFfb = DEFAULTS.sensoryFfb
      settings.showWakeRadar = DEFAULTS.showWakeRadar
      settings.logRateHz = DEFAULTS.logRateHz
      settings.downforceLossPct = DEFAULTS.downforceLossPct
      settings.slipstreamGainPct = DEFAULTS.slipstreamGainPct
      settings.buffetingPct = DEFAULTS.buffetingPct
      settings.groundEffectPct = DEFAULTS.groundEffectPct
      settings.yawCrosswindPct = DEFAULTS.yawCrosswindPct
      settings.wheelBrakeAeroPct = DEFAULTS.wheelBrakeAeroPct
      settings.thermalRainPct = DEFAULTS.thermalRainPct
      settings.wakeLength = DEFAULTS.wakeLength
      settings.showDebug3D = DEFAULTS.showDebug3D
      settings.autoRecordCsv = DEFAULTS.autoRecordCsv
      settings.showAdvancedTelemetry = DEFAULTS.showAdvancedTelemetry
      settings.abGapMeters = DEFAULTS.abGapMeters
      settings.abPhaseSec = DEFAULTS.abPhaseSec
      settings.simGapMeters = DEFAULTS.simGapMeters
      settings.simDurationSec = DEFAULTS.simDurationSec
      settings.simLaunchKmh = DEFAULTS.simLaunchKmh
    end

    ui.separator()
    ui.header('Tuning Multipliers')

    local dfVal = ui.slider('Downforce Loss %', settings.downforceLossPct, 0, 200, '%.0f%%')
    settings.downforceLossPct = math.floor(dfVal + 0.5)

    local slipVal = ui.slider('Slipstream Gain %', settings.slipstreamGainPct, 0, 200, '%.0f%%')
    settings.slipstreamGainPct = math.floor(slipVal + 0.5)

    local bufVal = ui.slider('Turbulence Buffeting %', settings.buffetingPct, 0, 200, '%.0f%%')
    settings.buffetingPct = math.floor(bufVal + 0.5)

    local geVal = ui.slider('Ground Effect %', settings.groundEffectPct, 0, 200, '%.0f%%')
    settings.groundEffectPct = math.floor(geVal + 0.5)

    local yawVal = ui.slider('Yaw & Crosswind %', settings.yawCrosswindPct, 0, 200, '%.0f%%')
    settings.yawCrosswindPct = math.floor(yawVal + 0.5)

    local wbVal = ui.slider('Wheel & Brake Aero %', settings.wheelBrakeAeroPct, 0, 200, '%.0f%%')
    settings.wheelBrakeAeroPct = math.floor(wbVal + 0.5)

    local trVal = ui.slider('Thermal & Rain Scale %', settings.thermalRainPct, 0, 200, '%.0f%%')
    settings.thermalRainPct = math.floor(trVal + 0.5)

    local lenVal = ui.slider('Wake Length (s)', settings.wakeLength, 0.5, 3.0, '%.2f s')
    settings.wakeLength = lenVal

    ui.separator()
    ui.header('Physics & Sensory Modules')

    if ui.checkbox('Inject Physics Forces (333 Hz)', settings.injectForces) then
      settings.injectForces = not settings.injectForces
    end
    if ui.itemHovered() then
      ui.setTooltip('Applies live wake forces to your car. Note: CSP physics.addForce invalidates timed hotlaps.')
    end

    if ui.checkbox('Inject Wake to AI Cars (Pack)', settings.injectAiWake) then
      settings.injectAiWake = not settings.injectAiWake
    end
    if ui.sameLine then ui.sameLine(0, 10) end
    if ui.checkbox('Active Radiator Thermal', settings.activeThermal) then
      settings.activeThermal = not settings.activeThermal
    end

    if ui.checkbox('De-Bias Native AC Slipstream', settings.debiasNativeSlip) then
      settings.debiasNativeSlip = not settings.debiasNativeSlip
    end
    if ui.sameLine then ui.sameLine(0, 10) end
    if ui.checkbox('3D VPM Wake', settings.useVpm) then
      settings.useVpm = not settings.useVpm
    end

    if ui.checkbox('Online RLS / KN5 LUT', settings.useSysId) then
      settings.useSysId = not settings.useSysId
    end
    if ui.sameLine then ui.sameLine(0, 10) end
    if ui.checkbox('4-Corner + Wheel Hubs', settings.injectWheelHubs) then
      settings.injectWheelHubs = not settings.injectWheelHubs
    end

    if ui.checkbox('Physical Brake Fade', settings.physicalBrakeFade) then
      settings.physicalBrakeFade = not settings.physicalBrakeFade
    end
    if ui.sameLine then ui.sameLine(0, 10) end
    if ui.checkbox('Tyre Dirty Heat', settings.activeTyreThermal) then
      settings.activeTyreThermal = not settings.activeTyreThermal
    end

    if ui.checkbox('Wake Audio', settings.sensoryAudio) then
      settings.sensoryAudio = not settings.sensoryAudio
    end
    if ui.sameLine then ui.sameLine(0, 10) end
    if ui.checkbox('FFB Feel', settings.sensoryFfb) then
      settings.sensoryFfb = not settings.sensoryFfb
    end

  elseif curTab == 3 then
    -- TAB 3: VISUALS, CAR GEOMETRY & WIND-TUNNEL CACHE
    ui.header('Visualizers & GPU Fluid')

    if ui.checkbox('3D Wake Debug Visualizer', settings.showDebug3D) then
      settings.showDebug3D = not settings.showDebug3D
    end
    if ui.sameLine then ui.sameLine(0, 10) end
    if ui.checkbox('GPU Fluid Shader', settings.useGpuFluid) then
      settings.useGpuFluid = not settings.useGpuFluid
    end

    if ui.checkbox('Show Heatmap', settings.showGpuHeatmap) then
      settings.showGpuHeatmap = not settings.showGpuHeatmap
    end
    if ui.sameLine then ui.sameLine(0, 10) end
    if ui.checkbox('Wake Radar', settings.showWakeRadar) then
      settings.showWakeRadar = not settings.showWakeRadar
    end
    if ui.sameLine then ui.sameLine(0, 10) end
    if ui.checkbox('CFD Sidecar', settings.useCfdSidecar) then
      settings.useCfdSidecar = not settings.useCfdSidecar
    end

    if settings.useCfdSidecar then
      ui.textColored(
        v4State.sidecarActive
          and string.format('3D LBM CFD: Live Hidden GPU Daemon (%.1f FPS | FL %.0f N | Drag %.0f N)', v4State.sidecarFps, v4State.sidecarFLN, v4State.sidecarDragN)
          or string.format('3D LBM CFD: Built-In Pre-Baked 256x256x4 (Auto | FL %.0f N | Drag %.0f N)', v4State.sidecarFLN, v4State.sidecarDragN),
        (v4State.sidecarActive or bakedCfd.isActive()) and colActive or colInfo
      )
    end
    if settings.showGpuHeatmap and settings.useGpuFluid then
      gpuFluid.drawUiHeatmap(150)
      if settings.showWakeRadar and ui.sameLine then
        ui.sameLine(0, 10)
      end
    end
    if settings.showWakeRadar then
      sensoryFx.drawWakeRadar(multiSlots, loggerCtx.multiCount, loggerCtx.advRes, 150)
    end

    ui.separator()
    ui.header('Car Geometry & Live Aero')

    ui.text(string.format('Size (W x H x L): %.2f x %.2f x %.2f m | Area: %.2f m2',
      playerMetrics.width, playerMetrics.height, playerMetrics.length, playerMetrics.frontalArea))
    ui.text(string.format('Wheelbase: %.2f m (F %+.2f / R %+.2f) | Mass: %.0f kg',
      playerMetrics.wheelbase, playerMetrics.frontAxleZ, playerMetrics.rearAxleZ, playerMetrics.mass))

    ui.text('Aero Source: ')
    ui.sameLine(0, 4)
    ui.textColored(telemetry.aeroSource, telemetry.aeroSource == 'Live CSP' and colActive or colInfo)
    ui.sameLine(0, 8)
    ui.textColored(string.format('(rho=%.3f kg/m3)', telemetry.airDensity), colMuted)

    ui.text(string.format('Live DF: F %.0f N / R %.0f N | Drag: %.0f N',
      telemetry.liveFrontDFN, telemetry.liveRearDFN, telemetry.liveDragN))
    ui.textColored(string.format('Tyre Loads: F %.0f N / R %.0f N (Aero Delta: %+.0f N)',
      telemetry.frontTyreLoadN, telemetry.rearTyreLoadN, telemetry.tyreAeroDeltaN), colMuted)

    ui.separator()
    ui.header('Wind-Tunnel & Per-Car Adaptation')

    ui.textColored(string.format('Wind-Tunnel Surfaces (CL*A): FW %.2f | Floor %.2f | Diff %.2f | RW %.2f (RLS x%.2f%s)',
      telemetry.surfCLFW, telemetry.surfCLFloor, telemetry.surfCLDiff, telemetry.surfCLRW,
      telemetry.rlsScale, telemetry.rlsCacheLoaded and ' Cached' or ''), colInfo)
    ui.textColored(string.format('SysID: %s %d samp (%.0f%% conf) | Live CL: %.2f CD: %.2f',
      telemetry.lutActive and 'LUT+' or 'RLS', telemetry.rlsSamples, telemetry.rlsConfidence * 100.0,
      telemetry.liveFrontCL + telemetry.liveRearCL, telemetry.liveCD), colMuted)

    if ui.button('Clear Car Cache') then
      local _, clrId = aeroSysId.clearCarCache(PLAYER_CAR_INDEX)
      v4State.cacheStatusMsg = 'Cleared cache for ' .. tostring(clrId ~= '' and clrId or 'this car')
    end
    ui.sameLine(0, 8)
    if ui.button('Clear All Caches') then
      local nClr = aeroSysId.clearAllCaches()
      v4State.cacheStatusMsg = string.format('Cleared %d car cache file(s)', nClr or 0)
    end
    if v4State.cacheStatusMsg ~= '' then
      ui.sameLine(0, 10)
      ui.textColored(v4State.cacheStatusMsg, colInfo)
    end
    ui.textColored('Cache files (~0.5 KB/car) stored in Documents\\Assetto Corsa\\logs\\TrueWake_rls_cache\\', colMuted)

  else
    -- TAB 4: TESTS, VALIDATION & CSV LOGGER
    ui.header('Capability & Track Auto-Check')
    if autoCheck.ran and autoCheck.trackCompat ~= trackAllowsApps then
      runAutoCheck()
    end
    local chkColor = (autoCheck.status == 'PASS') and colActive or colWarn
    ui.textColored('Auto-Check: ' .. autoCheck.status, chkColor)
    ui.sameLine(0, 12)
    if ui.button('Re-Run Auto-Check') then
      runAutoCheck()
    end
    ui.textColored(autoCheck.summary, colMuted)
    ui.text(string.format('Track: %s (Compat: %s, Spline: %.0fm) | Inject: %s',
      autoCheck.trackId, autoCheck.trackCompat and 'YES' or 'NO', autoCheck.splineLenM, autoCheck.injectionLabel))
    ui.text(string.format('Player Aero: %s (CL %.2f, CD %.2f) | GE %.0f%% | %s',
      autoCheck.playerAeroSource, autoCheck.playerCL, autoCheck.playerCD, autoCheck.groundEffectPct,
      autoCheck.isOpenWheel and 'Open-Wheel' or 'Closed-Fender'))
    ui.textColored(string.format('Sensors: RH=%s DRS=%s BrakeT=%s | Grid Emit: %d CSP / %d Wings / %d Geom',
      autoCheck.hasRideHeight and 'Y' or 'N',
      autoCheck.hasDRS and 'Y' or 'N',
      autoCheck.hasBrakeTemps and 'Y' or 'N',
      autoCheck.cspEmitCount, autoCheck.wingEmitCount, autoCheck.geomEmitCount), colMuted)

    ui.separator()
    ui.header('Hands-Free Real-Car Sim (AI Following)')

    local sGap = ui.slider('Follow Gap (m)', settings.simGapMeters, 8.0, 30.0, '%.1f m')
    settings.simGapMeters = sGap

    local sDur = ui.slider('Run Length (s)', settings.simDurationSec, 15.0, 600.0, '%.0f s')
    settings.simDurationSec = math.floor(sDur + 0.5)

    ui.textColored('Presets:', colMuted)
    ui.sameLine(0, 6)
    if ui.button('30s') then settings.simDurationSec = 30 end
    ui.sameLine(0, 4)
    if ui.button('2m') then settings.simDurationSec = 120 end
    ui.sameLine(0, 4)
    if ui.button('5m') then settings.simDurationSec = 300 end
    ui.sameLine(0, 4)
    if ui.button('10m') then settings.simDurationSec = 600 end
    ui.sameLine(0, 8)
    ui.textColored(string.format('(%.1f min / phase)', settings.simDurationSec / 60.0), colMuted)

    local sSpd = ui.slider('Roll Speed (km/h)', settings.simLaunchKmh, 80.0, 220.0, '%.0f km/h')
    settings.simLaunchKmh = math.floor(sSpd + 0.5)

    if autoSim.isActive() then
      if ui.button('Stop Real-Car Sim') then
        stopRealSim()
      end
      ui.sameLine(0, 10)
      local sPhase = autoSim.getPhase()
      local sRem = autoSim.getPhaseRemaining(settings)
      local remStr = (sRem >= 60.0)
        and string.format('%d:%02d', math.floor(sRem / 60.0), math.floor(sRem % 60.0))
        or string.format('%.1fs', sRem)
      local leadIdx = autoSim.getLeadCarIndex()
      local trailIdx = autoSim.getTrailCarIndex()
      local leadName = carProfiles.getCarName(leadIdx)
      if autoSim.getMode and autoSim.getMode() == 'CALIB' then
        ui.textColored(string.format('CALIBRATION [%s] (%s)', tostring(sPhase), remStr), colActive)
      elseif autoSim.getMode and autoSim.getMode() == 'SUITE' then
        ui.textColored(string.format('v4.0 SUITE [%s] (%s)', tostring(sPhase), remStr), colActive)
      elseif sPhase == 'REAL_TRUEWAKE' then
        ui.textColored(string.format('RUN B: TRUEWAKE 333Hz (%s)', remStr), colActive)
      else
        ui.textColored(string.format('RUN A: VANILLA BASE (%s)', remStr), colInfo)
      end
      if trailIdx >= 1 then
        local trailName = carProfiles.getCarName(trailIdx)
        ui.textColored(string.format('Train: %s (%.1fm) -> You -> %s (%.1fm)',
          trailName, autoSim.getTrailGapM(), leadName, autoSim.getLiveGapM()), colMuted)
      else
        ui.textColored(string.format('Lead: %s | Live Gap: %.1f m (Hands-Free)', leadName, autoSim.getLiveGapM()), colMuted)
      end
    else
      local canRun, cannotReason = autoSim.canStart()
      if canRun then
        if ui.button('Start Hands-Free Real-Car Sim') then
          startRealSim()
        end
        ui.sameLine(0, 8)
        if ui.button('Start v4.0 Auto-Test Suite (~56s)') then
          startSuiteSim()
        end
        if ui.button('Start Calibration Benchmark (~38s)') then
          startCalibSim()
        end
        ui.textColored('Autopilot Vanilla vs TrueWake | Suite | 220 km/h Controlled Calibration', colMuted)
      else
        ui.textColored('Unavailable: ' .. cannotReason, colWarn)
      end
      if simErrorMsg ~= '' then
        ui.textColored(simErrorMsg, colError)
      end
    end

    local suiteCard = autoSim.getSuiteScorecard and autoSim.getSuiteScorecard()
    if suiteCard and suiteCard.valid then
      ui.textColored(string.format('v4.0 Auto-Test Scorecard: %d / %d PASSED',
        suiteCard.passed, suiteCard.total),
        (suiteCard.passed == suiteCard.total) and colActive or colWarn)
      ui.textColored(string.format(' [%s] %s | %s', suiteCard.c1Pass and 'PASS' or 'FAIL', suiteCard.c1Label, suiteCard.c1Detail), suiteCard.c1Pass and colActive or colError)
      ui.textColored(string.format(' [%s] %s | %s', suiteCard.c2Pass and 'PASS' or 'FAIL', suiteCard.c2Label, suiteCard.c2Detail), suiteCard.c2Pass and colActive or colError)
      ui.textColored(string.format(' [%s] %s | %s', suiteCard.c3Pass and 'PASS' or 'FAIL', suiteCard.c3Label, suiteCard.c3Detail), suiteCard.c3Pass and colActive or colError)
      ui.textColored(string.format(' [%s] %s | %s', suiteCard.c4Pass and 'PASS' or 'FAIL', suiteCard.c4Label, suiteCard.c4Detail), suiteCard.c4Pass and colActive or colError)
      ui.textColored(string.format(' [%s] %s | %s', suiteCard.c5Pass and 'PASS' or 'FAIL', suiteCard.c5Label, suiteCard.c5Detail), suiteCard.c5Pass and colActive or colError)
      ui.textColored(string.format(' [%s] %s | %s', suiteCard.c6Pass and 'PASS' or 'FAIL', suiteCard.c6Label, suiteCard.c6Detail), suiteCard.c6Pass and colActive or colError)
      if suiteCard.reportPath and suiteCard.reportPath ~= '' then
        ui.textColored('Report: ' .. suiteCard.reportPath, colMuted)
      end
    end

    local calCard = autoSim.getCalibrationReport and autoSim.getCalibrationReport()
    if calCard and calCard.valid then
      ui.textColored(string.format('Calibration Benchmark (220 km/h): %d / %d PASSED',
        calCard.passed, calCard.total),
        (calCard.passed == calCard.total) and colActive or colWarn)
      ui.textColored(string.format(' [%s] %s | %s', calCard.c1Pass and 'PASS' or 'FAIL', calCard.c1Label, calCard.c1Detail), calCard.c1Pass and colActive or colError)
      ui.textColored(string.format(' [%s] %s | %s', calCard.c2Pass and 'PASS' or 'FAIL', calCard.c2Label, calCard.c2Detail), calCard.c2Pass and colActive or colError)
      ui.textColored(string.format(' [%s] %s | %s', calCard.c3Pass and 'PASS' or 'FAIL', calCard.c3Label, calCard.c3Detail), calCard.c3Pass and colActive or colError)
      ui.textColored(string.format(' [%s] %s | %s', calCard.c4Pass and 'PASS' or 'FAIL', calCard.c4Label, calCard.c4Detail), calCard.c4Pass and colActive or colError)
      if calCard.reportPath and calCard.reportPath ~= '' then
        ui.textColored('Calib Log: ' .. calCard.reportPath, colMuted)
      end
    end

    local realSum = autoSim.getSummary()
    if realSum.valid then
      ui.textColored(string.format('Real-Car Result vs %s (Gap %.1fm -> %.1fm):',
        realSum.leadCarName, realSum.vanAvgGapM, realSum.twAvgGapM), colInfo)
      ui.text(string.format('Speed Avg/Peak: %.1f/%.1f -> %.1f/%.1f km/h',
        realSum.vanAvgSpeed, realSum.vanPeakSpeed, realSum.twAvgSpeed, realSum.twPeakSpeed))
      ui.text(string.format('Distance: %.0f m -> %.0f m (%+.0f m)',
        realSum.vanDistM, realSum.twDistM, realSum.twDistM - realSum.vanDistM))
      ui.text(string.format('Expected Wash: F %.0f / R %.0f N | Slip: %.0f N',
        realSum.twExpectedFrontWash, realSum.twExpectedRearWash, realSum.twExpectedSlip))
      ui.textColored(string.format('Measured Load Drop: F %+.0f / R %+.0f N (Aero %+.0f N)',
        realSum.vanFrontLoad - realSum.twFrontLoad,
        realSum.vanRearLoad - realSum.twRearLoad,
        realSum.twTyreDelta - realSum.vanTyreDelta), colActive)
      ui.textColored(string.format('Avg |Steer|: %.1f -> %.1f deg | Off-Track: %d -> %d',
        realSum.vanSteerAbs, realSum.twSteerAbs, realSum.vanOffTrack, realSum.twOffTrack), colMuted)
      ui.text(string.format('Throttle: %.1f%% -> %.1f%% (%+.1f%%) | Brake: %.1f%% -> %.1f%%',
        realSum.vanAvgThrottle, realSum.twAvgThrottle, realSum.twAvgThrottle - realSum.vanAvgThrottle,
        realSum.vanAvgBrake, realSum.twAvgBrake))
      ui.textColored(string.format('Power: %.1f -> %.1f | Slip Saved: %.1f kW | Lead Thr: %.0f%%/%.0f%%',
        realSum.vanAvgPower, realSum.twAvgPower, realSum.twAvgSlipKw,
        realSum.vanAvgLeadThrottle, realSum.twAvgLeadThrottle), colInfo)
      if realSum.hasTrailCar and realSum.vanTrailSamples > 0 and realSum.twTrailSamples > 0 then
        ui.textColored(string.format('Trail Behind You (%s | Gap %.1fm -> %.1fm):',
          realSum.trailCarName, realSum.vanTrailAvgGapM, realSum.twTrailAvgGapM), colInfo)
        ui.text(string.format('Trail Spd Avg/Peak: %.1f/%.1f -> %.1f/%.1f km/h | Thr %.1f->%.1f%%',
          realSum.vanTrailAvgSpeed, realSum.vanTrailPeakSpeed,
          realSum.twTrailAvgSpeed, realSum.twTrailPeakSpeed,
          realSum.vanTrailAvgThrottle, realSum.twTrailAvgThrottle))
        ui.textColored(string.format('Trail Wash (F/R/Slip): %.0f/%.0f/%.0f N | Load Drop F %+.0f / R %+.0f N',
          realSum.twTrailExpectedFrontWash, realSum.twTrailExpectedRearWash, realSum.twTrailExpectedSlip,
          realSum.vanTrailFrontLoad - realSum.twTrailFrontLoad,
          realSum.vanTrailRearLoad - realSum.twTrailRearLoad), colActive)
      end
    end

    ui.separator()
    ui.header('Auto A/B Validation Bench')

    local gapVal = ui.slider('Test Gap (m)', settings.abGapMeters, 6.0, 40.0, '%.1f m')
    settings.abGapMeters = gapVal

    local phaseVal = ui.slider('Phase Length (s)', settings.abPhaseSec, 3.0, 10.0, '%.1f s')
    settings.abPhaseSec = phaseVal

    if abActive then
      if ui.button('Stop Auto A/B Test') then
        stopAbTest()
      end
      ui.sameLine(0, 10)
      local phaseLen = clamp(settings.abPhaseSec or 5.0, 3.0, 10.0)
      local rem = math.max(0, phaseLen - abPhaseTimer)
      if abPhase == 'GHOST_WAKE' then
        ui.textColored(string.format('GHOST WAKE ON (%.1fs) | Cycle %d', rem, abCycleCount + 1), colWarn)
      else
        ui.textColored(string.format('CLEAN AIR (%.1fs) | Cycle %d', rem, abCycleCount + 1), colInfo)
      end
      if telemetry.playerSpeedKmh < AB_MIN_SPEED_KMH then
        ui.textColored('Drive > 100 km/h for cycle load/accel averages.', colMuted)
      end
    else
      if ui.button('Start Auto A/B Test') then
        startAbTest()
      end
      ui.sameLine(0, 10)
      ui.textColored('Auto-cycles Clean Air vs Ghost Wake + CSV', colMuted)
    end

    if abSummary.valid then
      ui.textColored(string.format('Last Cycle (%d) | Avg Speed: %.1f -> %.1f km/h',
        abCycleCount, abSummary.avgSpeedClean, abSummary.avgSpeedWake), colInfo)
      ui.text(string.format('Expected Wash: F %.0f N / R %.0f N | Slip: %.0f N',
        abSummary.expectedFrontDropN, abSummary.expectedRearDropN, abSummary.avgSlipN))
      ui.textColored(string.format('Measured Load Drop: F %+.0f N / R %+.0f N | Accel: %+.2f m/s2',
        abSummary.measuredFrontLoadDeltaN, abSummary.measuredRearLoadDeltaN, abSummary.accelDeltaMs2), colActive)
    end

    ui.separator()
    local curRateHz = settings.logRateHz or 0
    local rateStr = (curRateHz > 0) and string.format('%d Hz', curRateHz) or 'MAX'
    ui.header(string.format('Telemetry Logger (Dual %s -> %.0f Hz: 288 + 64 cols)', rateStr, telemetryLogger.getActualHz()))

    ui.textColored('Log Rate:', colMuted)
    ui.sameLine(0, 6)
    if ui.button(curRateHz == 20 and '[20Hz]' or '20Hz') then settings.logRateHz = 20 end
    ui.sameLine(0, 4)
    if ui.button(curRateHz == 60 and '[60Hz]' or '60Hz') then settings.logRateHz = 60 end
    ui.sameLine(0, 4)
    if ui.button(curRateHz == 120 and '[120Hz]' or '120Hz') then settings.logRateHz = 120 end
    ui.sameLine(0, 4)
    if ui.button(curRateHz == 0 and '[MAX]' or 'MAX') then settings.logRateHz = 0 end

    if ui.checkbox('Auto-Record Live (> 10 km/h)', settings.autoRecordCsv) then
      settings.autoRecordCsv = not settings.autoRecordCsv
    end

    local recNow = telemetryLogger.isRecording()
    local mainRows = telemetryLogger.getSamples()
    local mRows = telemetryLogger.getMultiRows()
    local pMain, pMulti = telemetryLogger.getPaths()
    local logErr = telemetryLogger.getError()

    if recNow then
      if ui.button('Stop CSV Recording') then
        stopCsvRecording()
      end
      ui.sameLine(0, 10)
      ui.textColored(string.format('Recording (%d main | %d multi rows)', mainRows, mRows), colActive)
      ui.textColored(pMain .. ' & truewake_multicar.csv', colMuted)
    else
      if ui.button('Record CSV Telemetry') then
        startCsvRecording()
      end
      if mainRows > 0 then
        ui.sameLine(0, 10)
        ui.textColored(string.format('Saved %d main / %d multi rows', mainRows, mRows), colInfo)
      end
      if logErr then
        ui.textColored('Log Error: ' .. logErr, colError)
      end
    end
    ui.textColored('Overwrites the same 2 files per session; keep Auto-Record OFF for 0 MB log usage.', colMuted)
  end
end

---Draw a single wake ring buffer as a 3D ribbon (zero allocations).
---@param buf CarWakeBuffer|nil
---@param profile WakeCarProfile
---@param metrics WakeCarMetrics
---@param simTime number
---@param userWakeLen number
---@param maxNodes integer
---@param hasQuad boolean
local function drawBufferRibbon(buf, profile, metrics, simTime, userWakeLen, maxNodes, hasQuad)
  if not buf or buf.count < 2 then
    return
  end

  local maxAge = clamp(userWakeLen * (profile.wakeDuration / 1.5), 0.3, 3.0)
  local nodes = buf.nodes
  local head = buf.head
  local count = buf.count

  local hasPrev = false
  for step = 0, count - 1 do
    local idx = ((head - count + step + maxNodes) % maxNodes) + 1
    local node = nodes[idx]
    if node and node.active then
      local age = simTime - node.timestamp
      if age >= 0 and age <= maxAge then
        local ageNorm = age / maxAge
        -- Exact Pope/Schlichting turbulent expansion matching wake_math.lua 1-to-1
        local xDist = math.max(0.5, (node.speed or 30.0) * age)
        local slipR0 = math.max(0.75, node.slipRadius or ((node.radius or metrics.washRadius or 1.45) * 0.80))
        local washR0 = math.max(0.95, node.radius or metrics.washRadius or 1.45)
        local slipR = math.sqrt(slipR0 * slipR0 + 0.16 * xDist)
        local halfWidth = math.sqrt(washR0 * washR0 + 0.24 * xDist)
        local vortHalf = 0.42 * math.max(1.1, node.span or metrics.width or 1.85) + math.sqrt(0.08 + 0.035 * xDist) * 0.22
        local drsFade = node.drsActive and 0.76 or 1.0

        -- World-XZ horizontal perpendicular lateral vector from node side
        local latX = node.sideX or 1.0
        local latZ = node.sideZ or 0.0
        local latLen = math.sqrt(latX * latX + latZ * latZ)
        if latLen > 0.001 then
          local invLat = 1.0 / latLen
          latX = latX * invLat
          latZ = latZ * invLat
        else
          latX = 1.0
          latZ = 0.0
        end

        pB:set(node.px, node.py, node.pz)
        pBL:set(node.px - latX * halfWidth, node.py, node.pz - latZ * halfWidth)
        pBR:set(node.px + latX * halfWidth, node.py, node.pz + latZ * halfWidth)
        d3.sBL:set(node.px - latX * slipR, node.py + 0.03, node.pz - latZ * slipR)
        d3.sBR:set(node.px + latX * slipR, node.py + 0.03, node.pz + latZ * slipR)
        d3.vBL:set(node.px - latX * vortHalf, node.py + 0.26, node.pz - latZ * vortHalf)
        d3.vBR:set(node.px + latX * vortHalf, node.py + 0.26, node.pz + latZ * vortHalf)
        pDiffB:set(node.px, node.diffY or node.py, node.pz)

        if hasPrev then
          local sdx, sdy, sdz = pB.x - pA.x, pB.y - pA.y, pB.z - pA.z
          if (sdx * sdx + sdy * sdy + sdz * sdz) < 144.0 then
            local fade = math.exp(-age / math.max(0.25, userWakeLen)) * (1.0 - ageNorm * 0.45) * drsFade
            local r = 0.98
            local g = 0.46 + 0.36 * ageNorm
            local b = 0.14 + 0.20 * ageNorm

            ribbonColor.rgb:set(r, g, b)
            ribbonColor.mult = 0.18 * fade
            d3.slipQuadCol.rgb:set(0.12, 0.78, 1.0)
            d3.slipQuadCol.mult = 0.22 * fade
            d3.slipRailCol.rgb:set(0.25, 0.95, 1.0)
            d3.slipRailCol.mult = 0.85 * fade

            local clBoost = clamp((node.liftArea or 2.0) / 3.0, 0.4, 1.4)
            railColor.rgb:set(1.0, 0.58, 0.18)
            railColor.mult = 0.55 * fade * clBoost
            d3.vortCol.rgb:set(1.0 * clBoost, 0.36, 0.16)
            d3.vortCol.mult = 0.90 * fade
            centerColor.rgb:set(0.35 + 1.4 * fade, 1.7 * fade + 0.3, 2.2)
            centerColor.mult = 0.88 * fade
            diffColor.rgb:set(0.15, 2.0 * fade + 0.25, 2.2)
            diffColor.mult = 0.80 * fade

            if hasQuad then
              render.quad(pAL, pAR, pBR, pBL, ribbonColor, nil, true)
              render.quad(d3.sAL, d3.sAR, d3.sBR, d3.sBL, d3.slipQuadCol, nil, true)
            end
            render.debugLine(pA, pB, centerColor)
            render.debugLine(pAL, pBL, railColor)
            render.debugLine(pAR, pBR, railColor)
            render.debugLine(d3.sAL, d3.sBL, d3.slipRailCol)
            render.debugLine(d3.sAR, d3.sBR, d3.slipRailCol)
            render.debugLine(d3.vAL, d3.vBL, d3.vortCol)
            render.debugLine(d3.vAR, d3.vBR, d3.vortCol)
            render.debugLine(pDiffA, pDiffB, diffColor)
            if step % 6 == 0 then
              d3.ribCol.mult = 0.35 * fade
              render.debugLine(pBL, pBR, d3.ribCol)
            end
          end
        end

        pA:set(pB)
        pAL:set(pBL)
        pAR:set(pBR)
        d3.sAL:set(d3.sBL)
        d3.sAR:set(d3.sBR)
        d3.vAL:set(d3.vBL)
        d3.vAR:set(d3.vBR)
        pDiffA:set(pDiffB)
        hasPrev = true
      end
    end
  end
end

---Draw colored 3D wake ribbons behind moving vehicles (zero allocations).
function script.draw3D()
  if not settings.showDebug3D or not settings.enabled then
    return
  end

  if not render or not render.debugLine then
    return
  end

  local sim = ac.getSim()
  if not sim then
    return
  end

  local simTime = (sim.time or 0) * 0.001
  local carsCount = sim.carsCount or 0
  local maxNodes = wakeMath.MAX_NODES
  local userWakeLen = clamp(settings.wakeLength or 1.5, 0.5, 3.0)
  local hasQuad = render.quad ~= nil

  if render.setBlendMode and render.BlendMode then
    render.setBlendMode(render.BlendMode.AlphaBlend)
  end
  if render.setCullMode and render.CullMode then
    render.setCullMode(render.CullMode.None)
  end
  if render.setDepthMode and render.DepthMode then
    render.setDepthMode(render.DepthMode.ReadOnly)
  end

  if abActive then
    if abPhase == 'GHOST_WAKE' then
      drawBufferRibbon(
        wakeMath.getGhostBuffer(),
        carProfiles.getProfile(PLAYER_CAR_INDEX),
        carProfiles.getMetrics(PLAYER_CAR_INDEX),
        simTime,
        userWakeLen,
        maxNodes,
        hasQuad
      )
    end
    return
  end

  for i = 0, carsCount - 1 do
    drawBufferRibbon(
      wakeMath.getBuffer(i),
      carProfiles.getProfile(i),
      carProfiles.getMetrics(i),
      simTime,
      userWakeLen,
      maxNodes,
      hasQuad
    )
  end
end
