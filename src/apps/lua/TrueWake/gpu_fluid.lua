-- TrueWake v4.0: In-Game GPU 2.5D Eulerian Fluid Field Solver (HLSL Shader Ping-Pong)
-- Runs a 128x128 semi-Lagrangian velocity-vorticity Navier-Stokes proxy across a
-- sliding 220m x 220m track box centered on Car 0 via ui.ExtraCanvas:updateWithShader.

local M = {}

local GRID_RES = 256
local DOMAIN_M = 90.0
local MAX_SPLATS = 24

local initialized = false
local initFailed = false
local active = false
local canvasA = nil
local canvasB = nil
local visCanvas = nil
local useAAsTarget = true
local lastOriginX = 0.0
local lastOriginZ = 0.0
local hasOrigin = false
local activeCarSplats = 0

local splatPosVel = {}
local splatMeta = {}
for i = 1, MAX_SPLATS do
  splatPosVel[i] = vec4(0, 0, 0, 0)
  splatMeta[i] = vec4(0, 0, 0, 0)
end

local uVisVec = vec4(0, 1, 1, 0)
local visShaderValues = { uVis = uVisVec }

local shaderValues = {
  uSim = vec4(0.016, DOMAIN_M, 0, 0), -- x=dt, y=domainM, z=shiftU, w=shiftV
  uSplat0 = splatPosVel[1], uSplat1 = splatPosVel[2], uSplat2 = splatPosVel[3], uSplat3 = splatPosVel[4],
  uSplat4 = splatPosVel[5], uSplat5 = splatPosVel[6], uSplat6 = splatPosVel[7], uSplat7 = splatPosVel[8],
  uSplat8 = splatPosVel[9], uSplat9 = splatPosVel[10], uSplat10 = splatPosVel[11], uSplat11 = splatPosVel[12],
  uSplat12 = splatPosVel[13], uSplat13 = splatPosVel[14], uSplat14 = splatPosVel[15], uSplat15 = splatPosVel[16],
  uSplat16 = splatPosVel[17], uSplat17 = splatPosVel[18], uSplat18 = splatPosVel[19], uSplat19 = splatPosVel[20],
  uSplat20 = splatPosVel[21], uSplat21 = splatPosVel[22], uSplat22 = splatPosVel[23], uSplat23 = splatPosVel[24],
  uMeta0 = splatMeta[1], uMeta1 = splatMeta[2], uMeta2 = splatMeta[3], uMeta3 = splatMeta[4],
  uMeta4 = splatMeta[5], uMeta5 = splatMeta[6], uMeta6 = splatMeta[7], uMeta7 = splatMeta[8],
  uMeta8 = splatMeta[9], uMeta9 = splatMeta[10], uMeta10 = splatMeta[11], uMeta11 = splatMeta[12],
  uMeta12 = splatMeta[13], uMeta13 = splatMeta[14], uMeta14 = splatMeta[15], uMeta15 = splatMeta[16],
  uMeta16 = splatMeta[17], uMeta17 = splatMeta[18], uMeta18 = splatMeta[19], uMeta19 = splatMeta[20],
  uMeta20 = splatMeta[21], uMeta21 = splatMeta[22], uMeta22 = splatMeta[23], uMeta23 = splatMeta[24],
}

local FLUID_SHADER = [[
float4 splatCar(float2 uv, float4 pv, float4 meta, float domainM) {
  if (meta.z <= 0.001) return float4(0, 0, 0, 0);
  float2 d = (uv - pv.xy) * domainM;
  float r2 = dot(d, d);
  float sig2 = max(1.2, meta.x * meta.x * 0.90);
  float g = exp(-r2 / sig2);
  // RG = advected horizontal wake velocity, B = vorticity energy, A = pressure deficit
  return float4(pv.z * 0.03 * meta.z, pv.w * 0.03 * meta.z, meta.y * 0.45, meta.z * 0.75) * g;
}

float4 main(PS_IN pin) {
  float2 uvShift = pin.Tex + uSim.zw;
  if (uvShift.x < 0.0 || uvShift.x > 1.0 || uvShift.y < 0.0 || uvShift.y > 1.0) {
    return float4(0, 0, 0, 0);
  }

  float4 prev = txPrev.SampleLevel(samLinearClamp, uvShift, 0);
  float2 velUV = (prev.xy * 18.0) * (uSim.x / uSim.y);
  float2 advUV = clamp(uvShift - velUV, 0.002, 0.998);
  float4 f = txPrev.SampleLevel(samLinearClamp, advUV, 0);

  // Finite-difference curl & vorticity confinement
  float e = 1.0 / 256.0;
  float4 fL = txPrev.SampleLevel(samLinearClamp, advUV - float2(e, 0), 0);
  float4 fR = txPrev.SampleLevel(samLinearClamp, advUV + float2(e, 0), 0);
  float4 fD = txPrev.SampleLevel(samLinearClamp, advUV - float2(0, e), 0);
  float4 fU = txPrev.SampleLevel(samLinearClamp, advUV + float2(0, e), 0);
  float curl = (fR.y - fL.y) - (fU.x - fD.x);
  f.z = saturate(lerp(f.z, abs(curl) * 2.5, 0.25));

  // Decay old wakes cleanly over ~1.4s
  float decay = exp(-uSim.x * 0.85);
  f *= decay;

  // Splat all 24 active race cars
  float4 addV = 0;
  addV += splatCar(pin.Tex, uSplat0, uMeta0, uSim.y);
  addV += splatCar(pin.Tex, uSplat1, uMeta1, uSim.y);
  addV += splatCar(pin.Tex, uSplat2, uMeta2, uSim.y);
  addV += splatCar(pin.Tex, uSplat3, uMeta3, uSim.y);
  addV += splatCar(pin.Tex, uSplat4, uMeta4, uSim.y);
  addV += splatCar(pin.Tex, uSplat5, uMeta5, uSim.y);
  addV += splatCar(pin.Tex, uSplat6, uMeta6, uSim.y);
  addV += splatCar(pin.Tex, uSplat7, uMeta7, uSim.y);
  addV += splatCar(pin.Tex, uSplat8, uMeta8, uSim.y);
  addV += splatCar(pin.Tex, uSplat9, uMeta9, uSim.y);
  addV += splatCar(pin.Tex, uSplat10, uMeta10, uSim.y);
  addV += splatCar(pin.Tex, uSplat11, uMeta11, uSim.y);
  addV += splatCar(pin.Tex, uSplat12, uMeta12, uSim.y);
  addV += splatCar(pin.Tex, uSplat13, uMeta13, uSim.y);
  addV += splatCar(pin.Tex, uSplat14, uMeta14, uSim.y);
  addV += splatCar(pin.Tex, uSplat15, uMeta15, uSim.y);
  addV += splatCar(pin.Tex, uSplat16, uMeta16, uSim.y);
  addV += splatCar(pin.Tex, uSplat17, uMeta17, uSim.y);
  addV += splatCar(pin.Tex, uSplat18, uMeta18, uSim.y);
  addV += splatCar(pin.Tex, uSplat19, uMeta19, uSim.y);
  addV += splatCar(pin.Tex, uSplat20, uMeta20, uSim.y);
  addV += splatCar(pin.Tex, uSplat21, uMeta21, uSim.y);
  addV += splatCar(pin.Tex, uSplat22, uMeta22, uSim.y);
  addV += splatCar(pin.Tex, uSplat23, uMeta23, uSim.y);

  f.xy = clamp(f.xy + addV.xy * 0.45, -1.0, 1.0);
  f.z = saturate(f.z + addV.z * 0.55);
  f.w = saturate(f.w + addV.w * 0.65);
  return f;
}
]]

local HEATMAP_VIS_SHADER = [[
float4 main(PS_IN pin) {
  float rightNorm = pin.Tex.x - 0.5;
  float fwdNorm = 0.5 - pin.Tex.y;
  float2 worldUV = float2(0.5, 0.5) + uVis.xy * fwdNorm + uVis.zw * rightNorm;
  float4 f = txField.SampleLevel(samLinearClamp, clamp(worldUV, 0.002, 0.998), 0);

  float e = saturate(max(f.w * 1.6, max(f.z * 1.7, length(f.xy) * 1.9)));
  float3 baseCol = float3(0.05, 0.08, 0.14);
  float3 cBlue = float3(0.08, 0.36, 0.88);
  float3 cCyan = float3(0.10, 0.86, 0.96);
  float3 cYel = float3(0.98, 0.84, 0.16);
  float3 cRed = float3(1.00, 0.22, 0.08);

  float3 col = baseCol;
  col = lerp(col, cBlue, smoothstep(0.01, 0.22, e));
  col = lerp(col, cCyan, smoothstep(0.22, 0.48, e));
  col = lerp(col, cYel,  smoothstep(0.48, 0.74, e));
  col = lerp(col, cRed,  smoothstep(0.74, 1.00, e));

  // Subtle 20m / 40m range rings + crosshair axes in heading-up space
  float rUV = length(pin.Tex - float2(0.5, 0.5));
  float ring20 = smoothstep(0.007, 0.0, abs(rUV - 0.222));
  float ring40 = smoothstep(0.007, 0.0, abs(rUV - 0.444));
  float axisX = smoothstep(0.004, 0.0, abs(pin.Tex.x - 0.5));
  float axisY = smoothstep(0.004, 0.0, abs(pin.Tex.y - 0.5));
  float grid = max(max(ring20, ring40), max(axisX, axisY) * 0.55);
  col = lerp(col, float3(0.24, 0.32, 0.44), grid * 0.42);
  return float4(col, 1.0);
}
]]

local shaderTextures = { txPrev = false }
local shaderParams = {
  async = true,
  cacheKey = 4001,
  textures = shaderTextures,
  values = shaderValues,
  shader = FLUID_SHADER,
}

local visShaderTextures = { txField = false }
local visShaderParams = {
  async = true,
  cacheKey = 4002,
  textures = visShaderTextures,
  values = visShaderValues,
  shader = HEATMAP_VIS_SHADER,
}

local function ensureInit()
  if initialized or initFailed then
    return initialized
  end
  if not ui or type(ui.ExtraCanvas) ~= 'function' or not render then
    initFailed = true
    return false
  end
  local ok = pcall(function()
    local res = vec2(GRID_RES, GRID_RES)
    canvasA = ui.ExtraCanvas(res, 1):setName('TrueWake_GPUFluidA')
    canvasB = ui.ExtraCanvas(res, 1):setName('TrueWake_GPUFluidB')
    visCanvas = ui.ExtraCanvas(res, 1):setName('TrueWake_GPUFluidVis')
    if render.BlendMode and render.BlendMode.Opaque then
      shaderParams.blendMode = render.BlendMode.Opaque
      visShaderParams.blendMode = render.BlendMode.Opaque
    end
  end)
  if ok and canvasA and canvasB and visCanvas then
    initialized = true
    return true
  end
  initFailed = true
  return false
end

function M.reset()
  hasOrigin = false
  active = false
  activeCarSplats = 0
  if canvasA then pcall(function() canvasA:clear(rgbm(0, 0, 0, 0)) end) end
  if canvasB then pcall(function() canvasB:clear(rgbm(0, 0, 0, 0)) end) end
  if visCanvas then pcall(function() visCanvas:clear(rgbm(0.05, 0.08, 0.14, 1.0)) end) end
end

function M.update(dt, multiSlots, multiCount, carProfiles, enabled)
  if not enabled then
    active = false
    return false
  end
  if not ensureInit() then
    active = false
    return false
  end

  local car0 = ac.getCar(0)
  if not car0 or not car0.position then
    active = false
    return false
  end

  local safeDt = (dt and dt > 0.0005 and dt < 0.08) and dt or 0.016
  local ox = car0.position.x
  local oz = car0.position.z
  local shiftU, shiftV = 0.0, 0.0
  if hasOrigin then
    shiftU = (ox - lastOriginX) / DOMAIN_M
    shiftV = (oz - lastOriginZ) / DOMAIN_M
  end
  lastOriginX = ox
  lastOriginZ = oz
  hasOrigin = true

  shaderValues.uSim:set(safeDt, DOMAIN_M, shiftU, shiftV)

  local splatIdx = 0
  for s = 0, (multiCount or 1) - 1 do
    local sl = multiSlots and multiSlots[s] or nil
    if sl and sl.active then
      local c = ac.getCar(sl.carIdx)
      if c and c.isActive and c.position and (c.speedKmh or 0) > 18.0 and splatIdx < MAX_SPLATS then
        splatIdx = splatIdx + 1
        local u = 0.5 + (c.position.x - ox) / DOMAIN_M
        local v = 0.5 + (c.position.z - oz) / DOMAIN_M
        if u >= 0.02 and u <= 0.98 and v >= 0.02 and v <= 0.98 then
          local vel = c.velocity
          local vx = vel and vel.x or 0.0
          local vz = vel and vel.z or 0.0
          local met = carProfiles.getMetrics(sl.carIdx)
          local spNorm = math.min(1.5, (c.speedKmh or 0.0) / 260.0)
          splatPosVel[splatIdx]:set(u, v, vx, vz)
          splatMeta[splatIdx]:set(met.washRadius or 1.6, met.staticAeroFrontCL or 1.0, (met.emissionStrength or 1.0) * spNorm, 1.0)
        else
          splatMeta[splatIdx]:set(0, 0, 0, 0)
        end
      end
    end
  end
  activeCarSplats = splatIdx
  for k = splatIdx + 1, MAX_SPLATS do
    splatMeta[k]:set(0, 0, 0, 0)
  end

  local src = useAAsTarget and canvasB or canvasA
  local dst = useAAsTarget and canvasA or canvasB
  shaderTextures.txPrev = src
  local okDraw, ready = pcall(function()
    return dst:updateWithShader(shaderParams)
  end)
  if okDraw then
    useAAsTarget = not useAAsTarget
    active = (ready ~= false)
    if visCanvas then
      local look = c0 and c0.look or nil
      if not look and car0.look then look = car0.look end
      local side = car0.side
      local lx = look and look.x or 0.0
      local lz = look and look.z or 1.0
      local llen = math.sqrt(lx * lx + lz * lz)
      if llen > 1e-4 then lx, lz = lx / llen, lz / llen else lx, lz = 0.0, 1.0 end
      local sx = side and side.x or lx
      local sz = side and side.z or lz
      local slen = math.sqrt(sx * sx + sz * sz)
      if slen > 1e-4 then sx, sz = sx / slen, sz / slen else sx, sz = lz, -lx end
      uVisVec:set(lx, lz, sx, sz)
      visShaderTextures.txField = dst
      pcall(function() visCanvas:updateWithShader(visShaderParams) end)
    end
  else
    active = false
  end
  return active
end

function M.isActive()
  return active
end

function M.getSplatCount()
  return activeCarSplats
end

function M.getCanvas()
  return visCanvas or (useAAsTarget and canvasB or canvasA)
end

local imgSize = vec2(150, 150)
local hmP0 = vec2(0, 0)
local hmP1 = vec2(0, 0)
local hmCenter = vec2(0, 0)
local hmTxtPos = vec2(0, 0)
local hmBgCol = rgbm(0.05, 0.08, 0.14, 1.0)
local hmBorderCol = rgbm(0.28, 0.42, 0.58, 0.85)
local hmPlayerCol = rgbm(0.20, 1.00, 0.45, 1.0)
local hmTextCol = rgbm(0.75, 0.90, 1.00, 0.90)

function M.drawUiHeatmap(pxSize)
  local sz = pxSize or 150
  local ox = ui.getCursorX()
  local oy = ui.getCursorY()
  hmP0:set(ox, oy)
  hmP1:set(ox + sz, oy + sz)
  hmCenter:set(ox + sz * 0.5, oy + sz * 0.5)
  hmTxtPos:set(ox + 6, oy + 4)
  imgSize:set(sz, sz)

  if visCanvas and initialized then
    ui.image(visCanvas, imgSize)
  else
    ui.drawRectFilled(hmP0, hmP1, hmBgCol, 6)
    ui.dummy(imgSize)
  end
  ui.drawRect(hmP0, hmP1, hmBorderCol, 6, 0, 1)
  ui.drawCircleFilled(hmCenter, 3.8, hmPlayerCol, 12)
  ui.drawText('GPU CFD 90m', hmTxtPos, hmTextCol)
end

return M
