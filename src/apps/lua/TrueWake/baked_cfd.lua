-- TrueWake v5.1: Built-In Pre-Baked 256x256x4 GPU 3D LBM Wake Evaluator
-- Zero background scripts required during racing: evaluates the offline GPU-baked
-- 4-layer wake fields (def0 diffuser, def1 front-wing, def2 rear-wing, curl) across
-- all 24 active slots and blends 15% physical force feedback into TrueWake_MultiCarV4_24.

local M = {}

local MAX_SLOTS = 24
local fieldCache = {}
local activeBaked = false

local function clamp(v, lo, hi)
  if v ~= v then return lo end
  if v < lo then return lo end
  if v > hi then return hi end
  return v
end

local function loadField(clsName)
  local key = tostring(clsName or 'gt3_gte')
  local cached = fieldCache[key]
  if cached ~= nil then
    return cached or nil
  end
  local ok, tbl = pcall(require, 'wake_fields.' .. key)
  if ok and type(tbl) == 'table' and tbl.dx and tbl.dy and tbl.def1 then
    fieldCache[key] = tbl
    return tbl
  end
  fieldCache[key] = false
  return nil
end

local function resolveEmitterClass(carIdx, carProfiles, aeroSysId)
  if aeroSysId and aeroSysId.tryLoadLut then
    local lut = aeroSysId.tryLoadLut(carIdx)
    if lut and lut.aeroClass then
      return lut.aeroClass
    end
  end
  local prof = carProfiles and carProfiles.getProfile and carProfiles.getProfile(carIdx) or nil
  if prof and prof.label then
    local lbl = string.lower(prof.label)
    if string.find(lbl, 'formula', 1, true) then return 'formula_modern' end
    if string.find(lbl, 'lmp', 1, true) or string.find(lbl, 'proto', 1, true) then return 'lmp_proto' end
    if string.find(lbl, 'gt', 1, true) then return 'gt3_gte' end
  end
  return 'street_vintage_drift'
end

local function findAxisBracket(arr, val)
  local n = #arr
  if val <= arr[1] then return 1, 1, 0.0 end
  if val >= arr[n] then return n, n, 0.0 end
  for i = 1, n - 1 do
    local a, b = arr[i], arr[i + 1]
    if val >= a and val <= b then
      return i, i + 1, (b > a) and ((val - a) / (b - a)) or 0.0
    end
  end
  return 1, 1, 0.0
end

local function evalField(tbl, dx, dy, drsActive)
  local gx, gy = tbl.dx, tbl.dy
  local nx, ny = #gx, #gy
  local i0, i1, tx = findAxisBracket(gx, dx)
  local j0, j1, ty = findAxisBracket(gy, dy)
  local dOff = drsActive and (nx * ny) or 0

  local p00 = dOff + (i0 - 1) * ny + j0
  local p10 = dOff + (i1 - 1) * ny + j0
  local p01 = dOff + (i0 - 1) * ny + j1
  local p11 = dOff + (i1 - 1) * ny + j1

  local function lerp4(arr)
    local a = (arr[p00] or 0) * (1 - ty) + (arr[p01] or 0) * ty
    local b = (arr[p10] or 0) * (1 - ty) + (arr[p11] or 0) * ty
    return a * (1 - tx) + b * tx
  end

  return lerp4(tbl.def0), lerp4(tbl.def1), lerp4(tbl.def2), lerp4(tbl.vort)
end

function M.applyToMulti(multi, multiSlots, multiCount, carProfiles, aeroSysId, maxForceN)
  activeBaked = false
  if not multi or not multiSlots or (multiCount or 0) < 2 then
    return false, 0.0, 0.0
  end

  local limitF = maxForceN or 15000.0
  local playerFL, playerDrag = 0.0, 0.0
  local nSlots = math.min(MAX_SLOTS, multiCount)

  for mSlot = 0, nSlots - 1 do
    local sl = multiSlots[mSlot]
    if sl and sl.active and sl.carIdx >= 0 then
      local rCar = ac.getCar(sl.carIdx)
      if rCar and rCar.isActive and rCar.position and (rCar.speedKmh or 0.0) > 18.0 then
        local spMs = (rCar.speedKmh or 0.0) / 3.6
        local sumDef0, sumDef1, sumDef2, sumAsym = 0.0, 0.0, 0.0, 0.0
        local rPos = rCar.position

        for eSlot = 0, nSlots - 1 do
          if eSlot ~= mSlot then
            local eSl = multiSlots[eSlot]
            if eSl and eSl.active and eSl.carIdx >= 0 then
              local eCar = ac.getCar(eSl.carIdx)
              if eCar and eCar.isActive and eCar.position and eCar.look and (eCar.speedKmh or 0.0) > 18.0 then
                local dxW = rPos.x - eCar.position.x
                local dzW = rPos.z - eCar.position.z
                local distSq = dxW * dxW + dzW * dzW
                if distSq > 4.0 and distSq < 3300.0 then
                  local fwd = eCar.look
                  local side = eCar.side
                  local sx = side and side.x or -fwd.z
                  local sz = side and side.z or fwd.x
                  -- Distance behind emitter along its -look axis
                  local dxBehind = -(dxW * fwd.x + dzW * fwd.z)
                  local dyLat = dxW * sx + dzW * sz
                  if dxBehind >= 1.5 and dxBehind <= 54.0 and math.abs(dyLat) <= 5.0 then
                    local cls = resolveEmitterClass(eSl.carIdx, carProfiles, aeroSysId)
                    local fld = loadField(cls)
                    if fld then
                      local eDrs = (eCar.drsPresent and eCar.drsActive) == true
                      local d0, d1, d2, vort = evalField(fld, dxBehind, dyLat, eDrs)
                      local eMet = carProfiles.getMetrics(eSl.carIdx)
                      local clScale = clamp(((eMet and eMet.staticAeroTotalCL or 1.5) / math.max(0.4, fld.refCL or 1.5)), 0.5, 1.8)
                      sumDef0 = sumDef0 + d0 * (0.7 + 0.3 * clScale)
                      sumDef1 = sumDef1 + d1 * (0.7 + 0.3 * clScale)
                      sumDef2 = sumDef2 + d2 * (0.7 + 0.3 * clScale)
                      local signLat = (dyLat >= 0.0) and 1.0 or -1.0
                      sumAsym = sumAsym + clamp(vort * signLat * 0.14, -0.30, 0.30)
                    end
                  end
                end
              end
            end
          end
        end

        local netDef1 = clamp(sumDef1, 0.0, 0.45)
        if netDef1 > 0.002 then
          local netDef2 = clamp(0.5 * sumDef0 + 0.5 * sumDef2, 0.0, 0.45)
          local asym = clamp(sumAsym, -0.32, 0.32)
          local wRes = sl.wakeRes
          local rho = (wRes and wRes.airDensity and wRes.airDensity > 0.5) and wRes.airDensity or 1.225
          local qDyn = 0.5 * rho * spMs * spMs
          local rMet = carProfiles.getMetrics(sl.carIdx)
          local area = (rMet and rMet.frontalArea) or 1.45
          local cl = (wRes and wRes.liveTotalCL and wRes.liveTotalCL > 0.1) and wRes.liveTotalCL or ((rMet and rMet.staticAeroTotalCL) or 1.5)
          local cd = (wRes and wRes.liveCD and wRes.liveCD > 0.1) and wRes.liveCD or ((rMet and rMet.staticAeroCD) or 0.85)
          local baseDf = qDyn * cl
          local baseDr = qDyn * cd
          local nativeSlip = (wRes and wRes.nativeAcSlipPct or 0.0) * 0.01
          local netDragFrac = math.max(0.0, netDef1 * 0.88 - nativeSlip)

          local sFL = clamp(baseDf * 0.22 * netDef1 * (1.0 + asym), -limitF, limitF)
          local sFR = clamp(baseDf * 0.22 * netDef1 * (1.0 - asym), -limitF, limitF)
          local sRL = clamp(baseDf * 0.25 * netDef2 * (1.0 + asym * 0.7), -limitF, limitF)
          local sRR = clamp(baseDf * 0.25 * netDef2 * (1.0 - asym * 0.7), -limitF, limitF)
          local sDr = clamp(baseDr * netDragFrac, -limitF, limitF)

          local blend = 0.15
          multi.flLift[mSlot] = clamp(multi.flLift[mSlot] + (sFL - multi.flLift[mSlot]) * blend, -limitF, limitF)
          multi.frLift[mSlot] = clamp(multi.frLift[mSlot] + (sFR - multi.frLift[mSlot]) * blend, -limitF, limitF)
          multi.rlLift[mSlot] = clamp(multi.rlLift[mSlot] + (sRL - multi.rlLift[mSlot]) * blend, -limitF, limitF)
          multi.rrLift[mSlot] = clamp(multi.rrLift[mSlot] + (sRR - multi.rrLift[mSlot]) * blend, -limitF, limitF)
          multi.dragThrust[mSlot] = clamp(multi.dragThrust[mSlot] + (sDr - multi.dragThrust[mSlot]) * blend, -limitF, limitF)
          sl.sidecarDragN = sDr
          activeBaked = true
          if sl.carIdx == 0 then
            playerFL = sFL
            playerDrag = sDr
          end
        else
          sl.sidecarDragN = 0.0
        end
      end
    end
  end

  return activeBaked, playerFL, playerDrag
end

function M.isActive()
  return activeBaked
end

return M
