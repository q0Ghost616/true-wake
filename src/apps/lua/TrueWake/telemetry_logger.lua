-- TrueWake v3.0 Dual Synchronized 20 Hz Telemetry Logger
-- Writes:
--   1) truewake_telemetry.csv (188 columns: Car 0 physics, environment, CFD streams, tyre plumes, bow wave, Strouhal, thermal & rain)
--   2) truewake_multicar.csv  (48 columns/car/tick across PLAYER, LEAD, TRAIL, AI_NEAR synced by sim_time_s & ab_phase)

local M = {}

local recording = false
local csvFile = nil
local multiFile = nil
local csvPath = 'truewake_telemetry.csv'
local multiPath = 'truewake_multicar.csv'
local csvSamples = 0
local multiRows = 0
local flushCounter = 0
local lastError = nil

local function safeNum(v)
  if type(v) == 'number' and v == v then
    return v
  end
  return 0.0
end

local function sanitizeText(text)
  return string.gsub(tostring(text or ''), '[,;\r\n"]', ' ')
end

local function readTyreTemp(w)
  if not w then return 0.0 end
  local t = safeNum(w.tyreCoreTemperature)
  if t <= 1.0 then
    t = safeNum(w.tyreMiddleTemperature)
  end
  return t
end

local function readWheelBrakeTemp(w)
  if not w then return 0.0 end
  local t = safeNum(w.discTemperature)
  if t <= 5.0 then
    t = safeNum(w.brakeTemperature)
  end
  return t
end

local function resolvePaths()
  if type(ac.getFolder) == 'function' and ac.FolderID and ac.FolderID.Logs then
    local ok, dir = pcall(ac.getFolder, ac.FolderID.Logs)
    if ok and type(dir) == 'string' and dir ~= '' then
      return dir .. '/truewake_telemetry.csv', dir .. '/truewake_multicar.csv'
    end
  end
  return 'truewake_telemetry.csv', 'truewake_multicar.csv'
end

local HEADER_PART_1 =
  'sim_time_s,track_id,speed_kmh,player_car,player_class,width_m,height_m,length_m,frontal_area_m2,mass_kg,' ..
  'aero_source,air_density,live_front_cl,live_rear_cl,live_cd,live_front_df_n,live_rear_df_n,live_drag_n,' ..
  'front_tyre_load_n,rear_tyre_load_n,tyre_aero_delta_n,front_wash_n,front_loss_pct,floor_loss_pct,rear_wash_n,rear_loss_pct,' ..
  'slipstream_n,slip_gain_pct,wake_deficit_pct,upwash_deg,turb_intensity_pct,buf_x_n,buf_y_n,front_lat_n,rear_lat_n,' ..
  'floor_stall_pct,front_rh_m,rear_rh_m,aero_yaw_deg,crosswind_n,drs_lag_frac,brake_temp_c,brake_duct_drag_n,' ..
  'wheel_wake_drag_n,tire_squirt_n,closest_car,closest_width_m,closest_dist_m,closest_age_s,emit_cl,emit_cd,emit_drs,emit_src,' ..
  'physics_status,ab_phase,long_accel_ms2,throttle_pct,brake_pct,steer_deg,gear,rpm,drivetrain_power,drivetrain_torque,' ..
  'slipstream_kw,turbo_boost,kers_input,fuel_l,lat_g,lead_speed_kmh,lead_throttle_pct,' ..
  'wake_lat_offset_m,wake_vert_offset_m,wake_long_proj_m,wake_node_dist_m,wake_slip_radius_m,wake_wash_radius_m,' ..
  'wake_gauss_f,wake_gauss_m,wake_gauss_r,wake_emitter_count,cmd_front_lift_n,cmd_rear_lift_n,cmd_drag_thrust_n,cmd_front_lat_n,cmd_rear_lat_n,'

local HEADER_PART_2 =
  'inject_active,spline_pos,pos_x,pos_y,pos_z,wind_speed_kmh,wind_dir_deg,player_drs_active,wheels_outside,yaw_rate_rad_s,' ..
  'fl_load_n,fr_load_n,rl_load_n,rr_load_n,fl_slip_deg,fr_slip_deg,rl_slip_deg,rr_slip_deg,lead_spline_pos,lead_spline_gap_m,lead_brake_pct,' ..
  'ge_front_lift_n,ge_rear_lift_n,ge_drag_thrust_n,floor_stalled_flag,rake_mm,front_rh_vel_ms,rear_rh_vel_ms,' ..
  'yaw_front_lift_n,yaw_rear_lift_n,yaw_drag_n,crosswind_front_lat_n,crosswind_rear_lat_n,wake_front_lat_n,wake_rear_lat_n,' ..
  'drs_lag_rear_lift_n,drs_lag_drag_thrust_n,brake_front_lift_n,aero_balance_front_pct,' ..
  'fl_slip_ratio,fr_slip_ratio,rl_slip_ratio,rr_slip_ratio,fl_nd_slip,fr_nd_slip,rl_nd_slip,rr_nd_slip,' ..
  'fl_tyre_temp_c,fr_tyre_temp_c,rl_tyre_temp_c,rr_tyre_temp_c,fl_brake_temp_c,fr_brake_temp_c,rl_brake_temp_c,rr_brake_temp_c,' ..
  'fl_fy_n,fr_fy_n,rl_fy_n,rr_fy_n,fl_fx_n,fr_fx_n,rl_fx_n,rr_fx_n,vert_g,pitch_vel_rad_s,roll_vel_rad_s,' ..
  'emit_diffuser_cl,emit_wing_cl,emit_front_rh_m,emit_rear_rh_m,emit_rake_mm,diffuser_plume_h_m,diffuser_upwash_deg,' ..
  'wing_upwash_deg,diffuser_wash_f,diffuser_wash_m,diffuser_wash_r,wing_wash_f,wing_wash_r,' ..
  'tyre_plume_wash_f,tyre_plume_wash_m,bow_wave_rear_lift_n,bow_wave_drag_thrust_n,strouhal_hz,spray_drag_n,' ..
  'native_ac_slip_pct,base_air_density,roll_deg,roll_asym_lift_n,kerb_impulse_loss_n,front_flap_stall_n,beam_wing_stall_n,' ..
  'magnus_front_lift_n,magnus_rear_lift_n,water_temp_c,rad_cool_deficit_pct,engine_restrictor_pct,brake_fade_pct,' ..
  'own_rain_drag_n,rain_intensity,rain_water,solve_ms,lua_mem_kb,' ..
  'cmd_fl_lift_n,cmd_fr_lift_n,cmd_rl_lift_n,cmd_rr_lift_n,wheel_hub_fl_n,wheel_hub_fr_n,wheel_hub_rl_n,wheel_hub_rr_n,aero_roll_nm,aero_pitch_nm,aero_yaw_nm,brake_fade_force_n,' ..
  'vpm_wash_fl,vpm_wash_fr,vpm_wash_rl,vpm_wash_rr,vpm_vorticity,vpm_stretch,vpm_active_fils,rls_samples,rls_confidence,rls_front_cl0,rls_rear_cl0,rls_rake_slope,rls_residual_n,lut_active,lut_cl_total,' ..
  'wall_dist_l_m,wall_dist_r_m,wall_prox_pct,wall_side_force_n,plank_wear_mm,tyre_dirty_heat_c,engine_life,gpu_fluid_active,sidecar_active,sidecar_fps,sidecar_fl_n,sidecar_drag_n,log_target_hz,log_actual_hz,worker_tick_us,' ..
  'track_sector,track_dist_m,track_elevation_m,track_grade_pct,track_banking_deg,track_curvature_inv_m,track_turn_radius_m,track_zone_type,track_lat_norm,upcoming_turn_dist_m,' ..
  'fl_susp_travel_mm,fr_susp_travel_mm,rl_susp_travel_mm,rr_susp_travel_mm,fl_tyre_in_c,fr_tyre_in_c,rl_tyre_in_c,rr_tyre_in_c,fl_tyre_out_c,fr_tyre_out_c,rl_tyre_out_c,rr_tyre_out_c,fl_mz_nm,fr_mz_nm,rl_mz_nm,rr_mz_nm,fl_tyre_core_c,fr_tyre_core_c,rl_tyre_core_c,rr_tyre_core_c,' ..
  'fl_tyre_press_psi,fr_tyre_press_psi,rl_tyre_press_psi,rr_tyre_press_psi,fl_camber_deg,fr_camber_deg,rl_camber_deg,rr_camber_deg,fl_loaded_rad_m,fr_loaded_rad_m,rl_loaded_rad_m,rr_loaded_rad_m,' ..
  'local_vel_x_ms,local_vel_y_ms,local_vel_z_ms,ang_vel_pitch_dps,ang_vel_yaw_dps,ang_vel_roll_dps,cg_height_m,min_height_m,ground_dist_m,ac_water_temp_c,raw_eps_q_pct,net_eps_q_pct,native_ac_slip_n,total_slipstream_n,total_slip_pct,wake_body_vert_off_m\n'

local HEADER_MULTI =
  'sim_time_s,ab_phase,car_index,role,car_name,car_class,speed_kmh,spline_pos,throttle_pct,brake_pct,steer_deg,' ..
  'gear,rpm,drivetrain_power,drivetrain_torque,front_tyre_load_n,rear_tyre_load_n,lat_g,long_g,' ..
  'closest_emitter_idx,closest_emitter_name,emitter_dist_m,emitter_age_s,wake_deficit_pct,turb_intensity_pct,upwash_deg,' ..
  'front_wash_n,rear_wash_n,slipstream_n,diffuser_wash_m,wing_wash_f,tyre_plume_wash_f,tyre_plume_wash_m,' ..
  'bow_wave_rear_lift_n,bow_wave_drag_thrust_n,strouhal_hz,spray_drag_n,floor_stall_pct,front_flap_stall_n,beam_wing_stall_n,' ..
  'magnus_front_lift_n,magnus_rear_lift_n,water_temp_c,rad_cool_deficit_pct,engine_restrictor_pct,' ..
  'cmd_front_lift_n,cmd_rear_lift_n,cmd_drag_thrust_n,' ..
  'cmd_fl_lift_n,cmd_fr_lift_n,cmd_rl_lift_n,cmd_rr_lift_n,wheel_hub_f_n,brake_fade_force_n,vpm_wash_fl,vpm_wash_fr,vpm_vorticity,rls_confidence,wall_prox_pct,plank_wear_mm,tyre_dirty_heat_c,sidecar_drag_n,aero_roll_nm,aero_pitch_nm\n'

local mainBuf = {}
local mainBufLen = 0
local multiBuf = {}
local multiBufLen = 0
local FLUSH_CHUNK = 32
local lastLogSimTime = -1.0
local actualHz = 0.0

local function flushChunks()
  if csvFile and mainBufLen > 0 then
    csvFile:write(table.concat(mainBuf, '', 1, mainBufLen))
    mainBufLen = 0
  end
  if multiFile and multiBufLen > 0 then
    multiFile:write(table.concat(multiBuf, '', 1, multiBufLen))
    multiBufLen = 0
  end
end

function M.stop()
  recording = false
  flushChunks()
  if csvFile then
    pcall(function()
      csvFile:flush()
      csvFile:close()
    end)
    csvFile = nil
  end
  if multiFile then
    pcall(function()
      multiFile:flush()
      multiFile:close()
    end)
    multiFile = nil
  end
end

function M.start()
  M.stop()
  lastError = nil
  csvPath, multiPath = resolvePaths()

  local file, err = io.open(csvPath, 'w')
  if not file then
    lastError = tostring(err or 'Failed to open main telemetry CSV')
    ac.log('[TrueWake CSV] Could not open ' .. csvPath .. ': ' .. lastError)
    return false
  end

  local mFile, mErr = io.open(multiPath, 'w')
  if not mFile then
    ac.log('[TrueWake CSV] Multi-car CSV skipped (' .. tostring(mErr) .. ')')
  end

  csvFile = file
  multiFile = mFile
  csvSamples = 0
  multiRows = 0
  flushCounter = 0
  mainBufLen = 0
  multiBufLen = 0
  lastLogSimTime = -1.0
  actualHz = 0.0
  recording = true

  csvFile:write(HEADER_PART_1 .. HEADER_PART_2)
  csvFile:flush()
  if multiFile then
    multiFile:write(HEADER_MULTI)
    multiFile:flush()
  end

  ac.log('[TrueWake CSV] Recording dual CSV logs (288 + 64 cols): ' .. csvPath .. ' & ' .. multiPath)
  return true
end

function M.getActualHz()
  return actualHz
end

function M.isRecording()
  return recording
end

function M.getSamples()
  return csvSamples
end

function M.getMultiRows()
  return multiRows
end

function M.getPaths()
  return csvPath, multiPath
end

function M.getError()
  return lastError
end

local function writeMultiCarSlot(simTime, phaseLabel, slot, carProfiles, wakeMath)
  if not multiFile or not slot or not slot.active then
    return
  end

  local cIdx = slot.carIdx
  local car = ac.getCar(cIdx)
  if not car then
    return
  end

  local prof = carProfiles.getProfile(cIdx)
  local cName = sanitizeText(carProfiles.getCarName(cIdx))
  local w0 = car.wheels and car.wheels[0] or nil
  local w1 = car.wheels and car.wheels[1] or nil
  local w2 = car.wheels and car.wheels[2] or nil
  local w3 = car.wheels and car.wheels[3] or nil
  local flLoad = (w0 and safeNum(w0.load) or 0) + (w1 and safeNum(w1.load) or 0)
  local rlLoad = (w2 and safeNum(w2.load) or 0) + (w3 and safeNum(w3.load) or 0)

  local wRes = slot.wakeRes
  local aRes = slot.advRes

  local emitIdx = wRes and wRes.closestCarIndex or -1
  local emitName = 'Clean Air'
  if emitIdx == wakeMath.GHOST_INDEX then
    emitName = 'Ghost Emitter'
  elseif emitIdx >= 0 then
    emitName = sanitizeText(carProfiles.getCarName(emitIdx))
  end

  local mA = string.format(
    '%.3f,%s,%d,%s,%s,%s,%.2f,%.5f,%.2f,%.2f,%.2f,%d,%.1f,%.2f,%.2f,%.1f,%.1f,%.3f,%.3f,',
    simTime,
    phaseLabel,
    cIdx,
    slot.role or 'AI_NEAR',
    cName,
    prof.id or 'street',
    safeNum(car.speedKmh),
    safeNum(car.splinePosition),
    safeNum(car.gas) * 100.0,
    safeNum(car.brake) * 100.0,
    safeNum(car.steer),
    (type(car.gear) == 'number') and car.gear or 0,
    safeNum(car.rpm),
    safeNum(car.drivetrainPower),
    safeNum(car.drivetrainTorque),
    flLoad,
    rlLoad,
    car.acceleration and safeNum(car.acceleration.x) or 0.0,
    car.acceleration and safeNum(car.acceleration.z) or 0.0
  )

  local mB = string.format(
    '%d,%s,%.2f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,',
    emitIdx,
    emitName,
    wRes and safeNum(wRes.closestDist) or 999.0,
    wRes and safeNum(wRes.closestAge) or 0.0,
    wRes and safeNum(wRes.wakeDeficitPct) or 0.0,
    wRes and safeNum(wRes.turbulenceIntensity) or 0.0,
    wRes and safeNum(wRes.upwashAngleDeg) or 0.0,
    safeNum(slot.frontWashN),
    safeNum(slot.rearWashN),
    safeNum(slot.slipstreamN),
    wRes and safeNum(wRes.diffuserWashM) or 0.0,
    wRes and safeNum(wRes.wingWakeWashF) or 0.0,
    wRes and safeNum(wRes.tyrePlumeWashF) or 0.0,
    wRes and safeNum(wRes.tyrePlumeWashM) or 0.0
  )

  local mC = string.format(
    '%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,',
    wRes and safeNum(wRes.bowWaveRearLiftN) or 0.0,
    wRes and safeNum(wRes.bowWaveDragThrustN) or 0.0,
    wRes and safeNum(wRes.strouhalHz) or 0.0,
    wRes and safeNum(wRes.sprayDragN) or 0.0,
    aRes and safeNum(aRes.floorStallPct) or 0.0,
    aRes and safeNum(aRes.frontFlapStallN) or 0.0,
    aRes and safeNum(aRes.beamWingStallN) or 0.0,
    aRes and safeNum(aRes.magnusFrontLiftN) or 0.0,
    aRes and safeNum(aRes.magnusRearLiftN) or 0.0,
    aRes and safeNum(aRes.simWaterTempC) or 0.0,
    aRes and safeNum(aRes.radCoolDeficitPct) or 0.0,
    aRes and safeNum(aRes.engineRestrictorPct) or 0.0,
    safeNum(slot.cmdFrontLiftN),
    safeNum(slot.cmdRearLiftN),
    safeNum(slot.cmdDragThrustN)
  )

  local vRes = slot.vpmRes
  local sRes = slot.sysidRes
  local mD = string.format(
    '%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.2f,%.3f,%.1f,%.3f,%.2f,%.2f,%.1f,%.1f\n',
    (wRes and safeNum(wRes.frontLeftLift or (wRes.frontLift * 0.5)) or 0.0) + (aRes and safeNum(aRes.frontLeftLift) or 0.0),
    (wRes and safeNum(wRes.frontRightLift or (wRes.frontLift * 0.5)) or 0.0) + (aRes and safeNum(aRes.frontRightLift) or 0.0),
    (wRes and safeNum(wRes.rearLeftLift or (wRes.rearLift * 0.5)) or 0.0) + (aRes and safeNum(aRes.rearLeftLift) or 0.0),
    (wRes and safeNum(wRes.rearRightLift or (wRes.rearLift * 0.5)) or 0.0) + (aRes and safeNum(aRes.rearRightLift) or 0.0),
    aRes and safeNum(aRes.wheelHubFL + aRes.wheelHubFR) or 0.0,
    aRes and safeNum(aRes.brakeFadeForceN) or 0.0,
    vRes and safeNum(vRes.washFL) or 0.0,
    vRes and safeNum(vRes.washFR) or 0.0,
    vRes and safeNum(vRes.vorticity) or 0.0,
    sRes and safeNum(sRes.rlsConfidence) or 0.0,
    aRes and safeNum(aRes.wallProximityPct) or 0.0,
    aRes and safeNum(aRes.plankWearMm) or 0.0,
    aRes and safeNum(aRes.tyreDirtyHeatC) or 0.0,
    safeNum(slot.sidecarDragN),
    aRes and safeNum(aRes.aeroRollMomentNm) or 0.0,
    aRes and safeNum(aRes.aeroPitchMomentNm) or 0.0
  )

  multiBufLen = multiBufLen + 1
  multiBuf[multiBufLen] = mA .. mB .. mC .. mD
  multiRows = multiRows + 1
end

function M.writeTick(simTime, ctx)
  if not recording or not csvFile or not ctx then
    return
  end

  local telemetry = ctx.telemetry
  local carProfiles = ctx.carProfiles
  local wakeMath = ctx.wakeMath
  local autoSim = ctx.autoSim
  local advRes = ctx.advRes
  local wakeRes = ctx.wakeRes

  local playerProfile = carProfiles.getProfile(0)
  local playerMetrics = carProfiles.getMetrics(0)
  local playerName = sanitizeText(carProfiles.getCarName(0))

  local closestName = 'Clean Air'
  local closestWidth = 0.0
  local closestDist = 999.0
  local closestAge = 0.0
  if telemetry.closestCarIndex == wakeMath.GHOST_INDEX then
    closestName = 'Ghost Emitter (Test)'
    closestWidth = playerMetrics.width
    closestDist = telemetry.closestDist
    closestAge = telemetry.closestAge
  elseif telemetry.closestCarIndex >= 0 then
    closestName = sanitizeText(carProfiles.getCarName(telemetry.closestCarIndex))
    closestWidth = carProfiles.getMetrics(telemetry.closestCarIndex).width
    closestDist = telemetry.closestDist
    closestAge = telemetry.closestAge
  end

  local phaseLabel = autoSim.isActive() and autoSim.getPhase() or ctx.abPhase
  local emitSrc = sanitizeText(telemetry.emitterSource)

  local partA = string.format(
    '%.3f,%s,%.2f,%s,%s,%.3f,%.3f,%.3f,%.3f,%.1f,%s,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,',
    simTime,
    sanitizeText(ctx.trackId),
    telemetry.playerSpeedKmh,
    playerName,
    playerProfile.id,
    playerMetrics.width,
    playerMetrics.height,
    playerMetrics.length,
    playerMetrics.frontalArea,
    playerMetrics.mass,
    telemetry.aeroSource,
    telemetry.airDensity,
    telemetry.liveFrontCL,
    telemetry.liveRearCL,
    telemetry.liveCD,
    telemetry.liveFrontDFN,
    telemetry.liveRearDFN,
    telemetry.liveDragN,
    telemetry.frontTyreLoadN,
    telemetry.rearTyreLoadN,
    telemetry.tyreAeroDeltaN,
    telemetry.frontWashN,
    telemetry.frontLossPct,
    telemetry.floorLossPct,
    telemetry.rearWashN,
    telemetry.rearLossPct,
    telemetry.slipstreamN,
    telemetry.slipGainPct,
    telemetry.wakeDeficitPct,
    telemetry.upwashAngleDeg,
    telemetry.turbulenceIntensity
  )

  local partB = string.format(
    '%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.2f,%.2f,%.3f,%.1f,%.2f,%.2f,%.2f,%s,%.3f,%.2f,%.3f,%.3f,%.3f,%d,%s,%d,%s,%.3f,',
    telemetry.buffetingXN,
    telemetry.buffetingYN,
    telemetry.frontLatForceN,
    telemetry.rearLatForceN,
    telemetry.floorStallPct,
    telemetry.frontRH,
    telemetry.rearRH,
    telemetry.aeroYawDeg,
    telemetry.crosswindForceN,
    telemetry.drsLagFrac,
    telemetry.brakeTempC,
    telemetry.brakeDuctDragN,
    telemetry.wheelWakeDragN,
    telemetry.tireSquirtLossN,
    closestName,
    closestWidth,
    closestDist,
    closestAge,
    telemetry.emitterCL,
    telemetry.emitterCD,
    telemetry.emitterDRS and 1 or 0,
    emitSrc,
    ctx.statusCode,
    phaseLabel,
    ctx.longAccelMs2
  )

  local car0 = ac.getCar(0)
  local refIdx = autoSim.isActive() and autoSim.getLeadCarIndex() or telemetry.closestCarIndex
  local refCar = (refIdx >= 0) and ac.getCar(refIdx) or nil
  local slipstreamKw = (telemetry.slipstreamN * (telemetry.playerSpeedKmh / 3.6)) * 0.001

  local partC = string.format(
    '%.2f,%.2f,%.2f,%d,%.1f,%.2f,%.2f,%.3f,%.3f,%.3f,%.4f,%.3f,%.2f,%.2f,',
    car0 and (safeNum(car0.gas) * 100.0) or 0,
    car0 and (safeNum(car0.brake) * 100.0) or 0,
    car0 and safeNum(car0.steer) or 0,
    (car0 and type(car0.gear) == 'number') and car0.gear or 0,
    car0 and safeNum(car0.rpm) or 0,
    car0 and safeNum(car0.drivetrainPower) or 0,
    car0 and safeNum(car0.drivetrainTorque) or 0,
    slipstreamKw,
    car0 and safeNum(car0.turboBoost) or 0,
    car0 and safeNum(car0.kersInput) or 0,
    car0 and safeNum(car0.fuel) or 0,
    (car0 and car0.acceleration) and safeNum(car0.acceleration.x) or 0,
    refCar and safeNum(refCar.speedKmh) or 0,
    refCar and (safeNum(refCar.gas) * 100.0) or 0
  )

  local partD = string.format(
    '%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%d,%.2f,%.2f,%.2f,%.2f,%.2f,',
    telemetry.wakeLatOffsetM,
    telemetry.wakeVertOffsetM,
    telemetry.wakeLongProjM,
    telemetry.wakeNodeDistM,
    telemetry.wakeSlipRadiusM,
    telemetry.wakeWashRadiusM,
    telemetry.wakeGaussF,
    telemetry.wakeGaussM,
    telemetry.wakeGaussR,
    telemetry.wakeEmitterCount,
    telemetry.cmdFrontLiftN,
    telemetry.cmdRearLiftN,
    telemetry.cmdDragThrustN,
    telemetry.cmdFrontLatN,
    telemetry.cmdRearLatN
  )

  local sim = ac.getSim()
  local windVec = wakeMath.getWindVector()
  local windSpeedKmh = math.sqrt(windVec.x * windVec.x + windVec.z * windVec.z) * 3.6
  local windDirDeg = (sim and type(sim.windDirectionDeg) == 'number' and sim.windDirectionDeg == sim.windDirectionDeg) and sim.windDirectionDeg or 0
  local spline0 = (car0 and safeNum(car0.splinePosition)) or 0
  local px = (car0 and car0.position) and safeNum(car0.position.x) or 0
  local py = (car0 and car0.position) and safeNum(car0.position.y) or 0
  local pz = (car0 and car0.position) and safeNum(car0.position.z) or 0
  local playerDrs = (car0 and car0.drsActive == true) and 1 or 0
  local wheelsOut = (car0 and type(car0.wheelsOutside) == 'number') and car0.wheelsOutside or 0
  local yawRate = (car0 and car0.angularVelocity) and safeNum(car0.angularVelocity.y) or 0

  local w0 = (car0 and car0.wheels) and car0.wheels[0] or nil
  local w1 = (car0 and car0.wheels) and car0.wheels[1] or nil
  local w2 = (car0 and car0.wheels) and car0.wheels[2] or nil
  local w3 = (car0 and car0.wheels) and car0.wheels[3] or nil

  local leadSplinePos = (refCar and safeNum(refCar.splinePosition)) or 0
  local leadSplineGapM = 999.0
  if refCar then
    local trackLen = (sim and type(sim.trackLengthM) == 'number' and sim.trackLengthM > 50) and sim.trackLengthM or 5000.0
    local gap = ((leadSplinePos - spline0 + 1.0) % 1.0) * trackLen
    if gap > trackLen * 0.5 then
      gap = gap - trackLen
    end
    leadSplineGapM = gap
  end

  local partE = string.format(
    '%d,%.5f,%.2f,%.2f,%.2f,%.2f,%.1f,%d,%d,%.4f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.5f,%.2f,%.2f,',
    telemetry.injectActive and 1 or 0,
    spline0,
    px, py, pz,
    windSpeedKmh,
    windDirDeg,
    playerDrs,
    wheelsOut,
    yawRate,
    w0 and safeNum(w0.load) or 0,
    w1 and safeNum(w1.load) or 0,
    w2 and safeNum(w2.load) or 0,
    w3 and safeNum(w3.load) or 0,
    w0 and safeNum(w0.slipAngle) or 0,
    w1 and safeNum(w1.slipAngle) or 0,
    w2 and safeNum(w2.slipAngle) or 0,
    w3 and safeNum(w3.slipAngle) or 0,
    leadSplinePos,
    leadSplineGapM,
    (refCar and safeNum(refCar.brake) * 100.0) or 0
  )

  local partF = string.format(
    '%.2f,%.2f,%.2f,%d,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,',
    safeNum(telemetry.geFrontLiftN),
    safeNum(telemetry.geRearLiftN),
    safeNum(telemetry.geDragThrustN),
    telemetry.floorStalled and 1 or 0,
    safeNum(telemetry.rakeMm),
    safeNum(telemetry.frontRHVelMs),
    safeNum(telemetry.rearRHVelMs),
    safeNum(telemetry.yawFrontLiftN),
    safeNum(telemetry.yawRearLiftN),
    safeNum(telemetry.yawDragN),
    safeNum(telemetry.crosswindFrontLatN),
    safeNum(telemetry.crosswindRearLatN),
    safeNum(telemetry.wakeFrontLatN),
    safeNum(telemetry.wakeRearLatN),
    safeNum(telemetry.drsLagRearLiftN),
    safeNum(telemetry.drsLagDragThrustN),
    safeNum(telemetry.brakeFrontLiftN),
    safeNum(telemetry.aeroBalanceFrontPct)
  )

  local partG = string.format(
    '%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,',
    w0 and safeNum(w0.slipRatio) or 0,
    w1 and safeNum(w1.slipRatio) or 0,
    w2 and safeNum(w2.slipRatio) or 0,
    w3 and safeNum(w3.slipRatio) or 0,
    w0 and safeNum(w0.ndSlip) or 0,
    w1 and safeNum(w1.ndSlip) or 0,
    w2 and safeNum(w2.ndSlip) or 0,
    w3 and safeNum(w3.ndSlip) or 0,
    readTyreTemp(w0),
    readTyreTemp(w1),
    readTyreTemp(w2),
    readTyreTemp(w3),
    readWheelBrakeTemp(w0),
    readWheelBrakeTemp(w1),
    readWheelBrakeTemp(w2),
    readWheelBrakeTemp(w3)
  )

  local partH = string.format(
    '%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.3f,%.4f,%.4f,',
    w0 and safeNum(w0.fy) or 0,
    w1 and safeNum(w1.fy) or 0,
    w2 and safeNum(w2.fy) or 0,
    w3 and safeNum(w3.fy) or 0,
    w0 and safeNum(w0.fx) or 0,
    w1 and safeNum(w1.fx) or 0,
    w2 and safeNum(w2.fx) or 0,
    w3 and safeNum(w3.fx) or 0,
    (car0 and car0.acceleration) and safeNum(car0.acceleration.y) or 0,
    (car0 and car0.angularVelocity) and safeNum(car0.angularVelocity.x) or 0,
    (car0 and car0.angularVelocity) and safeNum(car0.angularVelocity.z) or 0
  )

  local partI = string.format(
    '%.3f,%.3f,%.4f,%.4f,%.1f,%.3f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,',
    telemetry.emitDiffuserCL,
    telemetry.emitWingCL,
    telemetry.emitFrontRH,
    telemetry.emitRearRH,
    telemetry.emitRakeMm,
    telemetry.diffuserPlumeHeightM,
    telemetry.diffuserUpwashDeg,
    telemetry.wingUpwashDeg,
    telemetry.diffuserWashF,
    telemetry.diffuserWashM,
    telemetry.diffuserWashR,
    telemetry.wingWakeWashF,
    telemetry.wingWakeWashR
  )

  local partJ = string.format(
    '%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,',
    wakeRes and safeNum(wakeRes.tyrePlumeWashF) or 0.0,
    wakeRes and safeNum(wakeRes.tyrePlumeWashM) or 0.0,
    wakeRes and safeNum(wakeRes.bowWaveRearLiftN) or 0.0,
    wakeRes and safeNum(wakeRes.bowWaveDragThrustN) or 0.0,
    wakeRes and safeNum(wakeRes.strouhalHz) or 0.0,
    wakeRes and safeNum(wakeRes.sprayDragN) or 0.0,
    wakeRes and (wakeRes.nativeAcSlipPct ~= nil and safeNum(wakeRes.nativeAcSlipPct) or safeNum(wakeRes.nativeAcSlipFrac) * 100.0) or 0.0,
    wakeRes and safeNum(wakeRes.baseAirDensity) or 1.225,
    advRes and safeNum(advRes.rollDeg) or 0.0,
    advRes and safeNum(advRes.rollAsymLiftN) or 0.0,
    advRes and safeNum(advRes.kerbImpulseLossN) or 0.0,
    advRes and safeNum(advRes.frontFlapStallN) or 0.0,
    advRes and safeNum(advRes.beamWingStallN) or 0.0
  )

  local partK = string.format(
    '%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.1f,',
    advRes and safeNum(advRes.magnusFrontLiftN) or 0.0,
    advRes and safeNum(advRes.magnusRearLiftN) or 0.0,
    advRes and safeNum(advRes.simWaterTempC) or 0.0,
    advRes and safeNum(advRes.radCoolDeficitPct) or 0.0,
    advRes and safeNum(advRes.engineRestrictorPct) or 0.0,
    advRes and safeNum(advRes.brakeFadePct) or 0.0,
    advRes and safeNum(advRes.ownRainDragN) or 0.0,
    advRes and safeNum(advRes.rainIntensity) or 0.0,
    advRes and safeNum(advRes.rainWater) or 0.0,
    safeNum(ctx.solveMs),
    collectgarbage('count')
  )

  local partL = string.format(
    '%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,',
    safeNum(telemetry.cmdFLLiftN),
    safeNum(telemetry.cmdFRLiftN),
    safeNum(telemetry.cmdRLLiftN),
    safeNum(telemetry.cmdRRLiftN),
    advRes and safeNum(advRes.wheelHubFL) or 0.0,
    advRes and safeNum(advRes.wheelHubFR) or 0.0,
    advRes and safeNum(advRes.wheelHubRL) or 0.0,
    advRes and safeNum(advRes.wheelHubRR) or 0.0,
    advRes and safeNum(advRes.aeroRollMomentNm) or 0.0,
    advRes and safeNum(advRes.aeroPitchMomentNm) or 0.0,
    advRes and safeNum(advRes.aeroYawMomentNm) or 0.0,
    advRes and safeNum(advRes.brakeFadeForceN) or 0.0
  )

  local vRes0 = ctx.vpmRes
  local sRes0 = ctx.sysidRes
  local partM = string.format(
    '%.4f,%.4f,%.4f,%.4f,%.2f,%.3f,%d,%d,%.3f,%.3f,%.3f,%.3f,%.1f,%d,%.3f,',
    vRes0 and safeNum(vRes0.washFL) or 0.0,
    vRes0 and safeNum(vRes0.washFR) or 0.0,
    vRes0 and safeNum(vRes0.washRL) or 0.0,
    vRes0 and safeNum(vRes0.washRR) or 0.0,
    vRes0 and safeNum(vRes0.vorticity) or 0.0,
    vRes0 and safeNum(vRes0.mutStretch) or 1.0,
    vRes0 and (vRes0.activeFilaments or 0) or 0,
    sRes0 and (sRes0.rlsSamples or 0) or 0,
    sRes0 and safeNum(sRes0.rlsConfidence) or 0.0,
    sRes0 and safeNum(sRes0.rlsFrontCL0) or 0.0,
    sRes0 and safeNum(sRes0.rlsRearCL0) or 0.0,
    sRes0 and safeNum(sRes0.rlsRakeSlope) or 0.0,
    sRes0 and safeNum(sRes0.rlsResidualN) or 0.0,
    (sRes0 and sRes0.lutActive) and 1 or 0,
    sRes0 and safeNum((sRes0.lutCLFront or 0) + (sRes0.lutCLRear or 0)) or 0.0
  )

  if lastLogSimTime >= 0 and simTime > lastLogSimTime + 0.0005 then
    local instHz = 1.0 / (simTime - lastLogSimTime)
    actualHz = (actualHz <= 0.1) and instHz or (actualHz + (instHz - actualHz) * 0.12)
  end
  lastLogSimTime = simTime

  local partN = string.format(
    '%.2f,%.2f,%.1f,%.2f,%.4f,%.2f,%.1f,%d,%d,%.1f,%.2f,%.2f,%.0f,%.1f,%.1f,',
    advRes and safeNum(advRes.wallDistL) or 50.0,
    advRes and safeNum(advRes.wallDistR) or 50.0,
    advRes and safeNum(advRes.wallProximityPct) or 0.0,
    advRes and safeNum(advRes.wallSideForceN) or 0.0,
    advRes and safeNum(advRes.plankWearMm) or 0.0,
    advRes and safeNum(advRes.tyreDirtyHeatC) or 0.0,
    safeNum(ctx.engineLife),
    ctx.gpuFluidActive and 1 or 0,
    ctx.sidecarActive and 1 or 0,
    safeNum(ctx.sidecarFps),
    safeNum(ctx.sidecarFLN),
    safeNum(ctx.sidecarDragN),
    safeNum(ctx.logTargetHz),
    actualHz,
    safeNum(ctx.workerTickUs)
  )

  local tCtx = ctx.trackCtx
  local partO = string.format(
    '%s,%.1f,%.2f,%.2f,%.2f,%.5f,%.1f,%s,%.3f,%.1f,',
    sanitizeText(tCtx and tCtx.sector or 'Main'),
    tCtx and safeNum(tCtx.distM) or 0.0,
    tCtx and safeNum(tCtx.elevM) or 0.0,
    tCtx and safeNum(tCtx.gradePct) or 0.0,
    tCtx and safeNum(tCtx.bankDeg) or 0.0,
    tCtx and safeNum(tCtx.curvInvM) or 0.0,
    tCtx and safeNum(tCtx.radiusM) or 9999.0,
    sanitizeText(tCtx and tCtx.zoneType or 'STRAIGHT'),
    tCtx and safeNum(tCtx.latNorm) or 0.0,
    tCtx and safeNum(tCtx.upcomingTurnM) or 999.0
  )

  local partP = string.format(
    '%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,',
    w0 and safeNum(w0.suspensionTravel) * 1000.0 or 0.0,
    w1 and safeNum(w1.suspensionTravel) * 1000.0 or 0.0,
    w2 and safeNum(w2.suspensionTravel) * 1000.0 or 0.0,
    w3 and safeNum(w3.suspensionTravel) * 1000.0 or 0.0,
    w0 and safeNum(w0.tyreInsideTemperature) or 0.0,
    w1 and safeNum(w1.tyreInsideTemperature) or 0.0,
    w2 and safeNum(w2.tyreInsideTemperature) or 0.0,
    w3 and safeNum(w3.tyreInsideTemperature) or 0.0,
    w0 and safeNum(w0.tyreOutsideTemperature) or 0.0,
    w1 and safeNum(w1.tyreOutsideTemperature) or 0.0,
    w2 and safeNum(w2.tyreOutsideTemperature) or 0.0,
    w3 and safeNum(w3.tyreOutsideTemperature) or 0.0,
    w0 and safeNum(w0.mz) or 0.0,
    w1 and safeNum(w1.mz) or 0.0,
    w2 and safeNum(w2.mz) or 0.0,
    w3 and safeNum(w3.mz) or 0.0,
    w0 and safeNum(w0.tyreCoreTemperature) or 0.0,
    w1 and safeNum(w1.tyreCoreTemperature) or 0.0,
    w2 and safeNum(w2.tyreCoreTemperature) or 0.0,
    w3 and safeNum(w3.tyreCoreTemperature) or 0.0
  )

  local partQ = string.format(
    '%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,',
    w0 and safeNum(w0.tyrePressure) or 0.0,
    w1 and safeNum(w1.tyrePressure) or 0.0,
    w2 and safeNum(w2.tyrePressure) or 0.0,
    w3 and safeNum(w3.tyrePressure) or 0.0,
    w0 and safeNum(w0.camber) or 0.0,
    w1 and safeNum(w1.camber) or 0.0,
    w2 and safeNum(w2.camber) or 0.0,
    w3 and safeNum(w3.camber) or 0.0,
    w0 and safeNum(w0.tyreLoadedRadius) or 0.0,
    w1 and safeNum(w1.tyreLoadedRadius) or 0.0,
    w2 and safeNum(w2.tyreLoadedRadius) or 0.0,
    w3 and safeNum(w3.tyreLoadedRadius) or 0.0
  )

  local partR = string.format(
    '%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f\n',
    (car0 and car0.localVelocity) and safeNum(car0.localVelocity.x) or 0.0,
    (car0 and car0.localVelocity) and safeNum(car0.localVelocity.y) or 0.0,
    (car0 and car0.localVelocity) and safeNum(car0.localVelocity.z) or 0.0,
    (car0 and car0.angularVelocity) and math.deg(safeNum(car0.angularVelocity.x)) or 0.0,
    (car0 and car0.angularVelocity) and math.deg(safeNum(car0.angularVelocity.y)) or 0.0,
    (car0 and car0.angularVelocity) and math.deg(safeNum(car0.angularVelocity.z)) or 0.0,
    car0 and safeNum(car0.cgHeight) or 0.0,
    car0 and safeNum(car0.minHeight) or 0.0,
    car0 and safeNum(car0.groundDistance) or 0.0,
    car0 and safeNum(car0.waterTemperature) or 0.0,
    safeNum(telemetry.rawEpsQPct),
    safeNum(telemetry.netEpsQPct),
    safeNum(telemetry.nativeAcSlipN),
    safeNum(telemetry.totalSlipstreamN),
    safeNum(telemetry.totalSlipGainPct),
    safeNum(telemetry.wakeBodyVertOffsetM)
  )

  mainBufLen = mainBufLen + 1
  mainBuf[mainBufLen] = partA .. partB .. partC .. partD .. partE .. partF .. partG .. partH .. partI .. partJ .. partK .. partL .. partM .. partN .. partO .. partP .. partQ .. partR
  csvSamples = csvSamples + 1

  if multiFile and ctx.multiSlots and (ctx.multiCount or 0) > 0 then
    for s = 0, ctx.multiCount - 1 do
      writeMultiCarSlot(simTime, phaseLabel, ctx.multiSlots[s], carProfiles, wakeMath)
    end
  end

  flushCounter = flushCounter + 1
  if flushCounter >= FLUSH_CHUNK or mainBufLen >= FLUSH_CHUNK then
    flushCounter = 0
    flushChunks()
    csvFile:flush()
    if multiFile then
      multiFile:flush()
    end
  end
end

return M
