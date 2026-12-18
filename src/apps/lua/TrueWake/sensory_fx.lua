-- TrueWake v5.0: Sensory Feedback (Procedural Wake Audio, FFB Dirty-Air Feel & 24-Car Wake Radar)
-- 100% zero-GC runtime (pre-allocated vec2/rgbm scratch values).

local M = {}

local audioInitAttempted = false
local evBuffet = nil
local evHiss = nil

local ffbBaseline = nil
local ffbLastWritten = nil

-- Pre-allocated ImGui scratch primitives (zero allocations inside draw/update)
local rPos0 = vec2(0, 0)
local rPos1 = vec2(0, 0)
local rSize = vec2(180, 180)
local rP1 = vec2(0, 0)
local rP2 = vec2(0, 0)
local rP3 = vec2(0, 0)

local colBg = rgbm(0.08, 0.10, 0.13, 0.92)
local colGrid = rgbm(0.24, 0.28, 0.34, 0.45)
local colPlayer = rgbm(0.25, 0.92, 0.48, 1.0)
local colAiClean = rgbm(0.55, 0.72, 0.95, 0.95)
local colAiWake = rgbm(0.98, 0.48, 0.22, 0.95)
local colConeClean = rgbm(0.32, 0.65, 0.96, 0.20)
local colConeWake = rgbm(0.96, 0.38, 0.18, 0.28)
local colWall = rgbm(0.95, 0.72, 0.20, 0.80)

local function clamp(v, lo, hi)
  if v ~= v then return lo end
  if v < lo then return lo end
  if v > hi then return hi end
  return v
end

local function ensureAudio()
  if audioInitAttempted then
    return (evBuffet ~= nil) or (evHiss ~= nil)
  end
  audioInitAttempted = true
  if not ac or not ac.AudioEvent or type(ac.AudioEvent.fromFile) ~= 'function' then
    return false
  end
  local baseDir = ''
  if ac.getFolder and ac.FolderID and ac.FolderID.ACAppsLua then
    baseDir = ac.getFolder(ac.FolderID.ACAppsLua) .. '/TrueWake/audio/'
  else
    baseDir = 'apps/lua/TrueWake/audio/'
  end

  local ok1, e1 = pcall(ac.AudioEvent.fromFile, {
    filename = baseDir .. 'wake_buffet.wav',
    use3D = false,
    loop = true,
  }, false)
  if ok1 and e1 then
    evBuffet = e1
    evBuffet.volume = 0.0
    evBuffet.cameraInteriorMultiplier = 1.0
    evBuffet.cameraExteriorMultiplier = 0.75
  end

  local ok2, e2 = pcall(ac.AudioEvent.fromFile, {
    filename = baseDir .. 'wake_hiss.wav',
    use3D = false,
    loop = true,
  }, false)
  if ok2 and e2 then
    evHiss = e2
    evHiss.volume = 0.0
    evHiss.cameraInteriorMultiplier = 1.0
    evHiss.cameraExteriorMultiplier = 0.85
  end
  return (evBuffet ~= nil) or (evHiss ~= nil)
end

local function muteAudio()
  if evBuffet and evBuffet:isValid() then
    evBuffet.volume = 0.0
    evBuffet:resumeIf(false)
  end
  if evHiss and evHiss:isValid() then
    evHiss.volume = 0.0
    evHiss:resumeIf(false)
  end
end

local function restoreFfb()
  if ffbBaseline ~= nil and ac and type(ac.setFFBMultiplier) == 'function' then
    pcall(ac.setFFBMultiplier, ffbBaseline)
    ffbLastWritten = nil
  end
end

function M.update(dt, simTime, sim, car0, wakeRes, advRes, settings)
  local active = settings and settings.enabled and sim and (not sim.isPaused) and (not sim.isReplayActive) and car0
  if not active then
    muteAudio()
    restoreFfb()
    return
  end

  local speedKmh = (wakeRes and wakeRes.playerSpeedKmh) or (car0.speedKmh or 0.0)
  local turb = clamp((wakeRes and wakeRes.turbulenceIntensity or 0.0) * 0.01, 0.0, 1.5)
  local def = clamp((wakeRes and wakeRes.wakeDeficitPct or 0.0) * 0.01, 0.0, 1.0)
  local strouhal = (wakeRes and wakeRes.strouhalHz) or 10.0
  local stallPct = (advRes and advRes.floorStallPct or 0.0) * 0.01

  -- 1) Procedural Buffeting & Turbulent Air Audio
  if settings.sensoryAudio and speedKmh > 35.0 then
    if ensureAudio() then
      local spScale = clamp((speedKmh - 35.0) / 180.0, 0.0, 1.0)
      local volB = clamp((turb * 0.42 + stallPct * 0.30) * spScale, 0.0, 0.65)
      local volH = clamp((def * 0.48 + turb * 0.25) * spScale, 0.0, 0.55)
      if evBuffet and evBuffet:isValid() then
        evBuffet.volume = volB
        evBuffet.pitch = clamp(0.75 + (strouhal / 26.0) * 0.55, 0.70, 1.45)
        evBuffet:resumeIf(volB > 0.015)
      end
      if evHiss and evHiss:isValid() then
        evHiss.volume = volH
        evHiss.pitch = clamp(0.85 + spScale * 0.45, 0.80, 1.35)
        evHiss:resumeIf(volH > 0.015)
      end
    end
  else
    muteAudio()
  end

  -- 2) Steering-Rack FFB Lightness Under Front-Wing Dirty Air
  if settings.sensoryFfb and ac and type(ac.setFFBMultiplier) == 'function' and type(car0.ffbMultiplier) == 'number' then
    local curFfb = car0.ffbMultiplier
    if curFfb > 0.05 and curFfb < 5.0 then
      if ffbBaseline == nil then
        ffbBaseline = curFfb
      elseif ffbLastWritten ~= nil and math.abs(curFfb - ffbLastWritten) > 0.015 then
        -- User manually changed FFB gain in-game -> track new baseline cleanly
        ffbBaseline = curFfb
      end
      local frontLossPct = (wakeRes and wakeRes.frontLossPct) or 0.0
      local ffbDrop = clamp(frontLossPct * 0.0045, 0.0, 0.18)
      local targetFfb = clamp(ffbBaseline * (1.0 - ffbDrop), 0.05, 5.0)
      if ffbLastWritten == nil or math.abs(targetFfb - ffbLastWritten) > 0.002 then
        pcall(ac.setFFBMultiplier, targetFfb)
        ffbLastWritten = targetFfb
      end
    end
  else
    restoreFfb()
  end
end

function M.drawWakeRadar(multiSlots, multiCount, advRes, sizePx)
  local sz = sizePx or 180
  local c0 = ac.getCar(0)
  if not c0 or not c0.position or not c0.look or not c0.side then
    return
  end

  local ox = ui.getCursorX()
  local oy = ui.getCursorY()
  local cx = ox + sz * 0.5
  local cy = oy + sz * 0.55
  local pxPerM = (sz * 0.48) / 80.0 -- +-80m range radius

  rPos0:set(ox, oy)
  rPos1:set(ox + sz, oy + sz)
  ui.drawRectFilled(rPos0, rPos1, colBg, 6)

  -- Range rings / crosshairs
  rP1:set(cx, oy + 6)
  rP2:set(cx, oy + sz - 6)
  ui.drawLine(rP1, rP2, colGrid, 1)
  rP1:set(ox + 6, cy)
  rP2:set(ox + sz - 6, cy)
  ui.drawLine(rP1, rP2, colGrid, 1)

  -- Track wall markers from advRes.wallDistL / wallDistR
  if advRes then
    if (advRes.wallDistL or 50) < 12.0 then
      local wx = cx - advRes.wallDistL * pxPerM * 2.5
      rP1:set(wx, oy + 12)
      rP2:set(wx, oy + sz - 12)
      ui.drawLine(rP1, rP2, colWall, 2)
    end
    if (advRes.wallDistR or 50) < 12.0 then
      local wx = cx + advRes.wallDistR * pxPerM * 2.5
      rP1:set(wx, oy + 12)
      rP2:set(wx, oy + sz - 12)
      ui.drawLine(rP1, rP2, colWall, 2)
    end
  end

  local p0 = c0.position
  local fwd = c0.look
  local rgt = c0.side

  -- Draw up to 23 opponent cars + trailing wake cones in Player-centered coordinates
  for s = 1, (multiCount or 1) - 1 do
    local sl = multiSlots and multiSlots[s] or nil
    if sl and sl.active and sl.carIdx > 0 then
      local ai = ac.getCar(sl.carIdx)
      if ai and ai.position and ai.look then
        local dx = ai.position.x - p0.x
        local dz = ai.position.z - p0.z
        local latM = dx * rgt.x + dz * rgt.z
        local fwdM = dx * fwd.x + dz * fwd.z
        if math.abs(latM) < 75.0 and math.abs(fwdM) < 82.0 then
          local sx = cx + latM * pxPerM
          local sy = cy - fwdM * pxPerM
          local aiFwdX = ai.look.x * rgt.x + ai.look.z * rgt.z
          local aiFwdY = -(ai.look.x * fwd.x + ai.look.z * fwd.z)
          local lenCone = clamp(((ai.speedKmh or 0) / 260.0) * 34.0, 8.0, 42.0) * pxPerM
          local widCone = 5.5 * pxPerM
          local bx = sx - aiFwdX * lenCone
          local by = sy - aiFwdY * lenCone
          local rx = -aiFwdY
          local ry = aiFwdX
          local inWake = (sl.wakeRes and (sl.wakeRes.wakeDeficitPct or 0) > 2.0)

          rP1:set(sx, sy)
          rP2:set(bx + rx * widCone, by + ry * widCone)
          rP3:set(bx - rx * widCone, by - ry * widCone)
          ui.drawTriangleFilled(rP1, rP2, rP3, inWake and colConeWake or colConeClean)
          ui.drawCircleFilled(rP1, 3.2, inWake and colAiWake or colAiClean, 10)
        end
      end
    end
  end

  -- Player car + wake cone at center
  rP1:set(cx, cy)
  rP2:set(cx - 5, cy + 28)
  rP3:set(cx + 5, cy + 28)
  ui.drawTriangleFilled(rP1, rP2, rP3, colConeClean)
  ui.drawCircleFilled(rP1, 4.0, colPlayer, 12)

  rSize:set(sz, sz)
  ui.dummy(rSize)
end

function M.dispose()
  if evBuffet then
    pcall(function()
      evBuffet:stop()
      if evBuffet.dispose then evBuffet:dispose() end
    end)
    evBuffet = nil
  end
  if evHiss then
    pcall(function()
      evHiss:stop()
      if evHiss.dispose then evHiss:dispose() end
    end)
    evHiss = nil
  end
  restoreFfb()
end

return M
