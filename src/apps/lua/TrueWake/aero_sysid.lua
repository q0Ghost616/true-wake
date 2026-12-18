-- TrueWake v4.0: Offline 4D KN5 LUT Loader + Online Clean-Air RLS Aero Self-Identification
-- Zero-GC 64-car state pool + 24-slot result pool:
--   1) Tries loading pre-baked read-only KN5 4D LUT module `car_luts/<safe_car_id>.lua`
--   2) Continuously identifies clean-air (CL_front, CL_rear, rakeSlope) via 4-param RLS regression
--      directly from live CSP wheel loads, ride heights, and speed (works even on encrypted mods).

local M = {}

M.MAX_SLOTS = 24
local MAX_CARS = 64
local FORGET_LAMBDA = 0.996

local function clamp(v, lo, hi)
  if v ~= v then return lo end
  if v < lo then return lo end
  if v > hi then return hi end
  return v
end

local function isFinite(v, lo, hi)
  if type(v) ~= 'number' or v ~= v then return false end
  if lo and v < lo then return false end
  if hi and v > hi then return false end
  return true
end

local function sanitizeId(carId)
  return string.gsub(tostring(carId or ''), '[^%w_]', '_')
end

local function resolveCacheDir()
  if ac and type(ac.getFolder) == 'function' and ac.FolderID and ac.FolderID.Logs then
    local ok, base = pcall(ac.getFolder, ac.FolderID.Logs)
    if ok and type(base) == 'string' and base ~= '' then
      return base .. '/TrueWake_rls_cache/'
    end
  end
  return 'TrueWake_rls_cache/'
end

local function ensureCacheDir(dir)
  if io and type(io.createDir) == 'function' then
    pcall(io.createDir, dir)
  end
end

local function deleteFileSafe(path)
  if io and type(io.deleteFile) == 'function' then
    pcall(io.deleteFile, path)
  end
  pcall(os.remove, path)
end

local lutCache = {} -- map carId -> table or false
local cacheLoadedIds = {} -- map carId -> true after disk check attempted

local function getLutForCar(carId)
  local key = tostring(carId or '')
  if key == '' then return nil end
  local cached = lutCache[key]
  if cached ~= nil then
    return cached or nil
  end
  local modName = 'car_luts.' .. sanitizeId(key)
  local ok, tbl = pcall(require, modName)
  if ok and type(tbl) == 'table' and tbl.clFront and tbl.clRear then
    lutCache[key] = tbl
    ac.log(string.format('[TrueWake SysID] Loaded 4D KN5 Aero LUT for "%s" (source=%s)', key, tostring(tbl.source or 'KN5')))
    return tbl
  end
  lutCache[key] = false
  return nil
end

local function newCarRlsState()
  return {
    samples = 0,
    -- 4 parameters: [1]=CL0, [2]=dCL/d(rhF_m), [3]=dCL/d(rake_m), [4]=dCL/d(yaw2)
    t1 = 1.6, t2 = -2.5, t3 = 3.0, t4 = -1.2,
    -- 4x4 flat covariance matrix P
    p11 = 4.0, p12 = 0.0, p13 = 0.0, p14 = 0.0,
    p21 = 0.0, p22 = 4.0, p23 = 0.0, p24 = 0.0,
    p31 = 0.0, p32 = 0.0, p33 = 4.0, p34 = 0.0,
    p41 = 0.0, p42 = 0.0, p43 = 0.0, p44 = 4.0,
    frontShareEma = 0.42,
    rlsScaleEma = 1.0,
    residualEma = 0.0,
    nextUpdateTime = 0.0,
    lastSavedSamples = 0,
    cacheLoaded = false,
    cacheSaved = false,
    surfFracFW = 0.26,
    surfFracFloor = 0.30,
    surfFracDiff = 0.20,
    surfFracRW = 0.24,
    estFrontCL = 0.0,
    estRearCL = 0.0,
    estCD = 0.0,
    lutValid = false,
    lastCarId = '',
  }
end

local function newSlotResult()
  return {
    lutActive = false,
    lutCLFront = 0.0,
    lutCLRear = 0.0,
    lutCD = 0.0,
    lutCLFrontWing = 0.0,
    lutCLFloor = 0.0,
    lutCLDiffuser = 0.0,
    lutCLRearWing = 0.0,
    surfFracFW = 0.26,
    surfFracFloor = 0.30,
    surfFracDiff = 0.20,
    surfFracRW = 0.24,
    rlsScale = 1.0,
    estFrontCL = 0.0,
    estRearCL = 0.0,
    estCD = 0.0,
    cacheLoaded = false,
    cacheSaved = false,
    rlsConfidence = 0.0,
    rlsSamples = 0,
    rlsFrontCL0 = 0.0,
    rlsRearCL0 = 0.0,
    rlsRakeSlope = 0.0,
    rlsResidualN = 0.0,
  }
end

local carStates = {}
for i = 0, MAX_CARS - 1 do
  carStates[i] = newCarRlsState()
end

local slotResults = {}
for s = 0, M.MAX_SLOTS - 1 do
  slotResults[s] = newSlotResult()
end

local function resetRls(st)
  st.samples = 0
  st.t1, st.t2, st.t3, st.t4 = 1.6, -2.5, 3.0, -1.2
  st.p11, st.p12, st.p13, st.p14 = 4.0, 0.0, 0.0, 0.0
  st.p21, st.p22, st.p23, st.p24 = 0.0, 4.0, 0.0, 0.0
  st.p31, st.p32, st.p33, st.p34 = 0.0, 0.0, 4.0, 0.0
  st.p41, st.p42, st.p43, st.p44 = 0.0, 0.0, 0.0, 4.0
  st.frontShareEma = 0.42
  st.rlsScaleEma = 1.0
  st.residualEma = 0.0
  st.nextUpdateTime = 0.0
  st.lastSavedSamples = 0
  st.cacheLoaded = false
  st.cacheSaved = false
  st.surfFracFW = 0.26
  st.surfFracFloor = 0.30
  st.surfFracDiff = 0.20
  st.surfFracRW = 0.24
  st.estFrontCL = 0.0
  st.estRearCL = 0.0
  st.estCD = 0.0
  st.lutValid = false
end

local function loadCarCache(carId, st)
  if type(carId) ~= 'string' or carId == '' or cacheLoadedIds[carId] then
    return false
  end
  cacheLoadedIds[carId] = true
  local path = resolveCacheDir() .. sanitizeId(carId) .. '.dat'
  local f = io.open(path, 'r')
  if not f then
    return false
  end
  local src = f:read('*a')
  f:close()
  if type(src) ~= 'string' or #src < 16 or #src > 16384 then
    return false
  end
  local okLoad, fn
  if type(loadstring) == 'function' then
    okLoad, fn = pcall(loadstring, src, '@rls_cache')
  elseif type(load) == 'function' then
    okLoad, fn = pcall(load, src, '@rls_cache', 't', {})
  end
  if not okLoad or type(fn) ~= 'function' then
    return false
  end
  if setfenv then
    pcall(setfenv, fn, {})
  end
  local okRun, tbl = pcall(fn)
  if not okRun or type(tbl) ~= 'table' or tbl.version ~= 1 then
    return false
  end
  if not (isFinite(tbl.samples, 15, 1000000)
      and isFinite(tbl.t1, 0.05, 8.0) and isFinite(tbl.t2, -25.0, 25.0)
      and isFinite(tbl.t3, -25.0, 25.0) and isFinite(tbl.t4, -20.0, 5.0)
      and isFinite(tbl.p11, 1e-6, 100.0) and isFinite(tbl.p22, 1e-6, 100.0)
      and isFinite(tbl.p33, 1e-6, 100.0) and isFinite(tbl.p44, 1e-6, 100.0)
      and isFinite(tbl.frontShareEma, 0.20, 0.72) and isFinite(tbl.rlsScaleEma, 0.40, 2.50)) then
    return false
  end

  st.samples = math.floor(tbl.samples)
  st.lastSavedSamples = st.samples
  st.t1, st.t2, st.t3, st.t4 = tbl.t1, tbl.t2, tbl.t3, tbl.t4
  st.p11, st.p22, st.p33, st.p44 = tbl.p11, tbl.p22, tbl.p33, tbl.p44
  st.p12 = isFinite(tbl.p12, -20, 20) and tbl.p12 or 0.0
  st.p13 = isFinite(tbl.p13, -20, 20) and tbl.p13 or 0.0
  st.p14 = isFinite(tbl.p14, -20, 20) and tbl.p14 or 0.0
  st.p21, st.p31, st.p41 = st.p12, st.p13, st.p14
  st.p23 = isFinite(tbl.p23, -20, 20) and tbl.p23 or 0.0
  st.p24 = isFinite(tbl.p24, -20, 20) and tbl.p24 or 0.0
  st.p32, st.p42 = st.p23, st.p24
  st.p34 = isFinite(tbl.p34, -20, 20) and tbl.p34 or 0.0
  st.p43 = st.p34
  st.frontShareEma = tbl.frontShareEma
  st.rlsScaleEma = tbl.rlsScaleEma
  st.residualEma = isFinite(tbl.residualEma, 0, 50000) and tbl.residualEma or 0.0
  st.cacheLoaded = true
  st.cacheSaved = true
  ac.log(string.format('[TrueWake SysID] Loaded isolated per-car RLS cache "%s" (n=%d scale=%.2f)', carId, st.samples, st.rlsScaleEma))
  return true
end

local function saveCarCache(carId, st)
  if type(carId) ~= 'string' or carId == '' or not st or (st.samples or 0) < 25 then
    return false
  end
  local dir = resolveCacheDir()
  ensureCacheDir(dir)
  local path = dir .. sanitizeId(carId) .. '.dat'
  local f = io.open(path, 'w')
  if not f then
    return false
  end
  f:write('-- TrueWake isolated per-car RLS wind-tunnel calibration cache (safe to delete anytime)\n')
  f:write('return {\n')
  f:write('  version = 1,\n')
  f:write(string.format("  carId = '%s',\n", string.gsub(carId, "'", '')))
  f:write(string.format('  samples = %d,\n', st.samples))
  f:write(string.format('  t1 = %.6f, t2 = %.6f, t3 = %.6f, t4 = %.6f,\n', st.t1, st.t2, st.t3, st.t4))
  f:write(string.format('  p11 = %.6f, p12 = %.6f, p13 = %.6f, p14 = %.6f,\n', st.p11, st.p12, st.p13, st.p14))
  f:write(string.format('  p22 = %.6f, p23 = %.6f, p24 = %.6f,\n', st.p22, st.p23, st.p24))
  f:write(string.format('  p33 = %.6f, p34 = %.6f, p44 = %.6f,\n', st.p33, st.p34, st.p44))
  f:write(string.format('  frontShareEma = %.6f, rlsScaleEma = %.6f, residualEma = %.3f,\n', st.frontShareEma, st.rlsScaleEma, st.residualEma))
  f:write('}\n')
  f:flush()
  f:close()
  st.lastSavedSamples = st.samples
  st.cacheSaved = true
  return true
end

function M.reset()
  for k in pairs(cacheLoadedIds) do
    cacheLoadedIds[k] = nil
  end
  for i = 0, MAX_CARS - 1 do
    resetRls(carStates[i])
  end
  for s = 0, M.MAX_SLOTS - 1 do
    local r = slotResults[s]
    r.lutActive = false
    r.lutCLFront = 0.0
    r.lutCLRear = 0.0
    r.lutCD = 0.0
    r.lutCLFrontWing = 0.0
    r.lutCLFloor = 0.0
    r.lutCLDiffuser = 0.0
    r.lutCLRearWing = 0.0
    r.surfFracFW = 0.26
    r.surfFracFloor = 0.30
    r.surfFracDiff = 0.20
    r.surfFracRW = 0.24
    r.rlsScale = 1.0
    r.estFrontCL = 0.0
    r.estRearCL = 0.0
    r.estCD = 0.0
    r.cacheLoaded = false
    r.cacheSaved = false
    r.rlsConfidence = 0.0
    r.rlsSamples = 0
    r.rlsFrontCL0 = 0.0
    r.rlsRearCL0 = 0.0
    r.rlsRakeSlope = 0.0
    r.rlsResidualN = 0.0
  end
end

-- Bilinear / trilinear evaluation inside baked LUT grid (zero allocations)
local function sampleAxisFrac(arr, val)
  local n = #arr
  if val <= arr[1] then return 1, 1, 0.0 end
  if val >= arr[n] then return n, n, 0.0 end
  for i = 1, n - 1 do
    local a, b = arr[i], arr[i + 1]
    if val >= a and val <= b then
      local t = (b > a) and ((val - a) / (b - a)) or 0.0
      return i, i + 1, t
    end
  end
  return 1, 1, 0.0
end

local function evalLut(lut, frontRhMm, rearRhMm, yawDeg, drsActive)
  local fGrid = lut.rhF
  local rGrid = lut.rhR
  local yGrid = lut.yaw
  if not (fGrid and rGrid and yGrid) then return false, 0, 0, 0, 0, 0, 0, 0 end

  local nF, nR, nY = #fGrid, #rGrid, #yGrid
  local i0, i1, tf = sampleAxisFrac(fGrid, frontRhMm)
  local j0, j1, tr = sampleAxisFrac(rGrid, rearRhMm)
  local k0, k1, ty = sampleAxisFrac(yGrid, math.abs(yawDeg))
  local dOff = drsActive and (nF * nR * nY) or 0

  local function idx(fi, ri, yi)
    return dOff + ((fi - 1) * nR + (ri - 1)) * nY + yi
  end

  local function interp3(tbl)
    local c000 = tbl[idx(i0, j0, k0)] or 0.0
    local c100 = tbl[idx(i1, j0, k0)] or 0.0
    local c010 = tbl[idx(i0, j1, k0)] or 0.0
    local c110 = tbl[idx(i1, j1, k0)] or 0.0
    local c001 = tbl[idx(i0, j0, k1)] or 0.0
    local c101 = tbl[idx(i1, j0, k1)] or 0.0
    local c011 = tbl[idx(i0, j1, k1)] or 0.0
    local c111 = tbl[idx(i1, j1, k1)] or 0.0

    local c00 = c000 + (c100 - c000) * tf
    local c10 = c010 + (c110 - c010) * tf
    local c01 = c001 + (c101 - c001) * tf
    local c11 = c011 + (c111 - c011) * tf
    local c0 = c00 + (c10 - c00) * tr
    local c1 = c01 + (c11 - c01) * tr
    return c0 + (c1 - c0) * ty
  end

  local lf = interp3(lut.clFront)
  local lr = interp3(lut.clRear)
  local lcd = interp3(lut.cd)
  local clFW = lut.clFrontWing and interp3(lut.clFrontWing) or ((lf + lr) * (lut.surfFracFW or 0.26))
  local clFl = lut.clFloor and interp3(lut.clFloor) or ((lf + lr) * (lut.surfFracFloor or 0.30))
  local clDf = lut.clDiffuser and interp3(lut.clDiffuser) or ((lf + lr) * (lut.surfFracDiff or 0.20))
  local clRW = lut.clRearWing and interp3(lut.clRearWing) or ((lf + lr) * (lut.surfFracRW or 0.24))
  return true, lf, lr, lcd, clFW, clFl, clDf, clRW
end

function M.tryLoadLut(carIdx)
  local carId = ac.getCarID and ac.getCarID(carIdx) or ''
  return getLutForCar(carId)
end

---Update online RLS aero self-identification & evaluate pre-baked 4D LUT for carIdx into slotIdx.
function M.updateForCar(carIdx, slotIdx, simTime, car, metrics, wakeRes, advRes, enabled)
  local sIdx = clamp(slotIdx or 0, 0, M.MAX_SLOTS - 1)
  local cIdx = clamp(carIdx or 0, 0, MAX_CARS - 1)
  local res = slotResults[sIdx]
  local st = carStates[cIdx]

  if not car or not enabled then
    res.lutActive = false
    return res
  end

  local carId = ac.getCarID and ac.getCarID(cIdx) or ''
  if carId ~= '' then
    st.lastCarId = carId
    if not st.cacheLoaded and not cacheLoadedIds[carId] then
      loadCarCache(carId, st)
    end
  end

  local speedMs = math.max(0.0, car.speedMs or 0.0)
  local rhF = (advRes and advRes.rhFrontMm) or 30.0
  local rhR = (advRes and advRes.rhRearMm) or 45.0
  local yawDeg = (advRes and advRes.aeroYawDeg) or 0.0
  local drsNow = (car.drsActive == true)

  -- 1) Evaluate Pre-Baked 4-Surface 4D KN5 LUT if available
  local lut = getLutForCar(carId)
  if lut then
    local ok, lf, lr, lcd, clFW, clFl, clDf, clRW = evalLut(lut, rhF, rhR, yawDeg, drsNow)
    res.lutActive = ok
    res.lutCLFront = lf
    res.lutCLRear = lr
    res.lutCD = lcd
    res.lutCLFrontWing = clFW
    res.lutCLFloor = clFl
    res.lutCLDiffuser = clDf
    res.lutCLRearWing = clRW
    local surfSum = clFW + clFl + clDf + clRW
    if surfSum > 0.02 then
      st.surfFracFW = clFW / surfSum
      st.surfFracFloor = clFl / surfSum
      st.surfFracDiff = clDf / surfSum
      st.surfFracRW = clRW / surfSum
    else
      st.surfFracFW = lut.surfFracFW or 0.26
      st.surfFracFloor = lut.surfFracFloor or 0.30
      st.surfFracDiff = lut.surfFracDiff or 0.20
      st.surfFracRW = lut.surfFracRW or 0.24
    end
    st.lutValid = ok
  else
    res.lutActive = false
    res.lutCLFront = 0.0
    res.lutCLRear = 0.0
    res.lutCD = 0.0
    res.lutCLFrontWing = 0.0
    res.lutCLFloor = 0.0
    res.lutCLDiffuser = 0.0
    res.lutCLRearWing = 0.0
    st.lutValid = false
  end

  -- 2) Online Clean-Air 4-Parameter Recursive Least Squares Self-ID
  local wakeDef = wakeRes and (wakeRes.wakeDeficitPct or 0.0) or 0.0
  if (simTime >= st.nextUpdateTime) and speedMs > 28.0 and wakeDef < 1.8 and car.wheels and car.acceleration then
    local latG = math.abs(car.acceleration.x or 0.0)
    local longG = math.abs(car.acceleration.z or 0.0)
    local w0, w1, w2, w3 = car.wheels[0], car.wheels[1], car.wheels[2], car.wheels[3]
    if latG < 1.4 and longG < 1.2 and w0 and w1 and w2 and w3 then
      local flLoad = (w0.load or 0.0) + (w1.load or 0.0)
      local rlLoad = (w2.load or 0.0) + (w3.load or 0.0)
      if flLoad > 400.0 and rlLoad > 400.0 then
        st.nextUpdateTime = simTime + 0.10 -- 10 Hz clean-air RLS regression
        local mass = (metrics and metrics.mass) or 800.0
        local area = (metrics and metrics.frontalArea) or 1.48
        local rho = (wakeRes and wakeRes.baseAirDensity and wakeRes.baseAirDensity > 0.5) and wakeRes.baseAirDensity or 1.19
        local q = 0.5 * rho * speedMs * speedMs
        local dfObs = (flLoad + rlLoad) - mass * 9.81
        local yObs = clamp(dfObs / math.max(100.0, q * area), -0.5, 6.5)

        local x1 = 1.0
        local x2 = clamp((rhF - 20.0) * 0.01, -0.05, 0.15)
        local x3 = clamp(((rhR - rhF) - 15.0) * 0.01, -0.10, 0.25)
        local yr = math.rad(yawDeg)
        local x4 = yr * yr

        -- Matrix-vector product Px = P * x
        local px1 = st.p11 * x1 + st.p12 * x2 + st.p13 * x3 + st.p14 * x4
        local px2 = st.p21 * x1 + st.p22 * x2 + st.p23 * x3 + st.p24 * x4
        local px3 = st.p31 * x1 + st.p32 * x2 + st.p33 * x3 + st.p34 * x4
        local px4 = st.p41 * x1 + st.p42 * x2 + st.p43 * x3 + st.p44 * x4

        local denom = FORGET_LAMBDA + (x1 * px1 + x2 * px2 + x3 * px3 + x4 * px4)
        local invDen = 1.0 / math.max(1e-6, denom)
        local k1, k2, k3, k4 = px1 * invDen, px2 * invDen, px3 * invDen, px4 * invDen

        local yPred = st.t1 * x1 + st.t2 * x2 + st.t3 * x3 + st.t4 * x4
        local err = yObs - yPred
        local errN = math.abs(err) * q * area

        st.t1 = clamp(st.t1 + k1 * err, 0.0, 6.5)
        st.t2 = clamp(st.t2 + k2 * err, -25.0, 25.0)
        st.t3 = clamp(st.t3 + k3 * err, -25.0, 25.0)
        st.t4 = clamp(st.t4 + k4 * err, -20.0, 5.0)

        -- P = (P - k * (x^T * P)) / lambda; note (x^T * P) == Px for symmetric P
        local invLam = 1.0 / FORGET_LAMBDA
        st.p11 = (st.p11 - k1 * px1) * invLam
        st.p12 = (st.p12 - k1 * px2) * invLam
        st.p13 = (st.p13 - k1 * px3) * invLam
        st.p14 = (st.p14 - k1 * px4) * invLam
        st.p21 = (st.p21 - k2 * px1) * invLam
        st.p22 = (st.p22 - k2 * px2) * invLam
        st.p23 = (st.p23 - k2 * px3) * invLam
        st.p24 = (st.p24 - k2 * px4) * invLam
        st.p31 = (st.p31 - k3 * px1) * invLam
        st.p32 = (st.p32 - k3 * px2) * invLam
        st.p33 = (st.p33 - k3 * px3) * invLam
        st.p34 = (st.p34 - k3 * px4) * invLam
        st.p41 = (st.p41 - k4 * px1) * invLam
        st.p42 = (st.p42 - k4 * px2) * invLam
        st.p43 = (st.p43 - k4 * px3) * invLam
        st.p44 = (st.p44 - k4 * px4) * invLam

        local fShareObs = clamp(flLoad / (flLoad + rlLoad), 0.20, 0.70)
        st.frontShareEma = st.frontShareEma + (fShareObs - st.frontShareEma) * 0.08
        st.residualEma = (st.samples == 0) and errN or (st.residualEma + (errN - st.residualEma) * 0.12)
        local lutTotCL = res.lutActive and (res.lutCLFront + res.lutCLRear) or 0.0
        if lutTotCL > 0.08 then
          local scObs = clamp((yObs * area) / lutTotCL, 0.40, 2.50)
          st.rlsScaleEma = st.rlsScaleEma + (scObs - st.rlsScaleEma) * 0.06
        end
        st.samples = st.samples + 1
        if carId ~= '' and st.samples >= 40 and (st.samples - st.lastSavedSamples) >= 50 then
          saveCarCache(carId, st)
        end
      end
    end
  end

  local conf = clamp(st.samples / 80.0, 0.0, 1.0)
  local scBlend = res.lutActive and (1.0 + (st.rlsScaleEma - 1.0) * conf) or 1.0
  if res.lutActive then
    res.lutCLFront = (res.lutCLFront or 0.0) * scBlend
    res.lutCLRear = (res.lutCLRear or 0.0) * scBlend
    res.lutCLFrontWing = (res.lutCLFrontWing or 0.0) * scBlend
    res.lutCLFloor = (res.lutCLFloor or 0.0) * scBlend
    res.lutCLDiffuser = (res.lutCLDiffuser or 0.0) * scBlend
    res.lutCLRearWing = (res.lutCLRearWing or 0.0) * scBlend
    st.estFrontCL = res.lutCLFront
    st.estRearCL = res.lutCLRear
    st.estCD = res.lutCD
  else
    local areaGuess = (metrics and metrics.frontalArea) or 1.48
    local rlsTot = st.t1 * areaGuess
    st.estFrontCL = rlsTot * st.frontShareEma
    st.estRearCL = rlsTot * (1.0 - st.frontShareEma)
    st.estCD = areaGuess * 0.65
  end

  res.surfFracFW = st.surfFracFW
  res.surfFracFloor = st.surfFracFloor
  res.surfFracDiff = st.surfFracDiff
  res.surfFracRW = st.surfFracRW
  res.rlsScale = scBlend
  res.estFrontCL = st.estFrontCL
  res.estRearCL = st.estRearCL
  res.estCD = st.estCD
  res.cacheLoaded = st.cacheLoaded
  res.cacheSaved = st.cacheSaved
  res.rlsSamples = st.samples
  res.rlsConfidence = conf
  res.rlsFrontCL0 = st.t1 * st.frontShareEma
  res.rlsRearCL0 = st.t1 * (1.0 - st.frontShareEma)
  res.rlsRakeSlope = st.t3
  res.rlsResidualN = st.residualEma
  return res
end

function M.getCarSurfaceState(carIdx)
  local st = carStates[clamp(carIdx or 0, 0, MAX_CARS - 1)]
  if not st then return nil end
  return st, clamp(st.samples / 80.0, 0.0, 1.0)
end

function M.saveAllDirty()
  local saved = 0
  for i = 0, MAX_CARS - 1 do
    local st = carStates[i]
    if st and st.lastCarId ~= '' and st.samples >= 25 and st.samples > st.lastSavedSamples then
      if saveCarCache(st.lastCarId, st) then
        saved = saved + 1
      end
    end
  end
  return saved
end

function M.clearCarCache(carIdx)
  local cIdx = clamp(carIdx or 0, 0, MAX_CARS - 1)
  local st = carStates[cIdx]
  local carId = (st and st.lastCarId ~= '') and st.lastCarId or (ac.getCarID and ac.getCarID(cIdx) or '')
  if carId ~= '' then
    deleteFileSafe(resolveCacheDir() .. sanitizeId(carId) .. '.dat')
    cacheLoadedIds[carId] = nil
  end
  if st then
    resetRls(st)
  end
  for s = 0, M.MAX_SLOTS - 1 do
    slotResults[s].rlsSamples = 0
    slotResults[s].rlsConfidence = 0.0
    slotResults[s].cacheLoaded = false
    slotResults[s].cacheSaved = false
  end
  ac.log(string.format('[TrueWake SysID] Cleared RLS cache for car="%s" (slot %d)', tostring(carId), cIdx))
  return true, carId
end

function M.clearAllCaches()
  local dir = resolveCacheDir()
  local deleted = 0
  if io and type(io.scanDir) == 'function' then
    pcall(io.scanDir, dir, '*.dat', function(fileName)
      deleteFileSafe(dir .. fileName)
      deleted = deleted + 1
    end)
  end
  for k in pairs(cacheLoadedIds) do
    deleteFileSafe(dir .. sanitizeId(k) .. '.dat')
  end
  M.reset()
  ac.log(string.format('[TrueWake SysID] Cleared ALL per-car RLS caches (files=%d)', deleted))
  return deleted
end

function M.getSlotResult(slotIdx)
  return slotResults[clamp(slotIdx or 0, 0, M.MAX_SLOTS - 1)]
end

return M
