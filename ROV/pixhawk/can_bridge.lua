-- /APM/scripts/can_bridge.lua
-- ==============================================================================
-- ArduSub Raw CAN-to-RC Bridge & Command Translation Layer
-- Target: Pixhawk 4 running ArduSub v4.7.3+
-- Project: UStall ROV 2026
-- ==============================================================================
--
-- PURPOSE:
--   Translates raw CAN frames from the topside PC GUI (via USB-CAN adapter)
--   into ArduSub RC channel overrides, motor tests, parameter R/W, IMU telemetry,
--   and arm/disarm actions.
--
-- FLIGHT MODES (ArduSub):
--   0  = STABILIZE (Attitude stabilization via IMU)
--   2  = ALT_HOLD  (Depth hold via Jetson MS5837-02BA01 -> CAN ID 185 -> AP_Baro)
--   19 = MANUAL    (Direct open-loop manual thrust, no sensor feedback)
-- ==============================================================================

local SCRIPT_NAME    = "ROV CAN bridge"
local SCRIPT_VERSION = "1.12"

-- CAN Driver handles (lazy initialized in update loop to prevent boot race conditions)
local can_dev1       = nil
local can_dev2       = nil
local active_can_dev = nil
local tx_frame       = nil

-- ==============================================================================
-- CAN Arbitration IDs & Safety Constants
-- (Grouped in a single table to stay well below ArduPilot Lua's local limit)
-- ==============================================================================
local C = {
    CAN_BUFFER_SIZE        = 25,
    CAN_TX_TIMEOUT_US      = 30000, -- 30 ms deadline (safe for 125 kbps burst TX)
    CYCLE_TIME_MS          = 10,    -- Fixed 100 Hz loop

    -- IDs received from PC Topside GUI (GUI -> Pixhawk)
    RX_HEALTH              = 40,
    RX_ARM_THRUSTERS       = 60,
    RX_DISARM_THRUSTERS    = 70,
    RX_CTRL_MANUAL         = 90,
    RX_CTRL_STABILIZE      = 100,
    RX_CTRL_DEPTH_HOLD     = 110,
    RX_PARAM               = 120,
    RX_TEST_MOTOR          = 170,
    RX_IMU_CONFIG          = 180,
    RX_BARO_DEPTH          = 185,   -- External MS5837-02BA01 depth/pressure from Jetson (does NOT count as topside activity)

    -- IDs sent to PC Topside GUI (Pixhawk -> GUI)
    TX_HEALTH              = 41,
    TX_ARM_THRUSTERS       = 61,
    TX_DISARM_THRUSTERS    = 71,
    TX_PARAM               = 121,
    TX_TEST_MOTOR          = 171,
    TX_IMU_CONFIG          = 181,
    TX_IMU_ATT             = 182,
    TX_IMU_GYRO            = 183,
    TX_IMU_ACCEL           = 184,

    -- Generic Parameter Protocol status codes (TX_PARAM byte 2)
    PARAM_NOT_FOUND        = 0,
    PARAM_OK               = 1,
    PARAM_INVALID_VALUE    = 2,
    PARAM_WRITE_FAILED     = 3,
    PARAM_DISARM_REQUIRED  = 4,
    PARAM_INCOMPLETE       = 5,
    PARAM_MAX_NAME_LEN     = 16,

    -- Health payload markers (avoids ping-pong loops on IDs 40/41)
    HEALTH_GUI_PROBE       = 1,
    HEALTH_ROV_PING        = 2,

    -- AHRS IMU Telemetry constants
    IMU_MASK_ALL           = 7,     -- Bit 0=Att, 1=Gyro, 2=Accel
    IMU_MAX_RATE_HZ        = 50,
    IMU_IDLE_TIMEOUT_MS    = 15000,
    BARO_MIN_DMBAR         = 1000,  -- 100.0 mbar physical lower sanity bound
    BARO_MAX_DMBAR         = 30000, -- 3000.0 mbar physical upper sanity bound
    BARO_MIN_TEMP_CC       = -2000, -- -20.00 C physical lower sanity bound (MS5837-02BA01 datasheet)
    BARO_MAX_TEMP_CC       = 8500,  -- +85.00 C physical upper sanity bound (MS5837-02BA01 datasheet)
    RAD_TO_DEG             = 57.29577951308232,

    -- Timing & Safety Limits
    CONTROL_DLC            = 6,
    MOTOR_TEST_DLC         = 7,
    MAX_FRAMES_PER_DEVICE  = 25,
    WATCHDOG_TIMEOUT_MS    = 500,
    OVERRIDE_REFRESH_MS    = 200,   -- Keep-alive refresh rate during neutral/auto-surface hold
    HEARTBEAT_INTERVAL_MS  = 2000,
    MAX_MISSED_HEARTBEATS  = 2,
    SURFACE_THROTTLE_PWM   = 1550,
    MAX_SURFACE_DURATION_MS= 30000,
    MAX_MOTOR_TEST_MS      = 2000,
    MODE_RETRY_INTERVAL_MS = 1000,
    DISARM_RETRY_INTERVAL_MS = 1000,
}

-- Recognized standard 11-bit RX IDs handled by this bridge (O(1) filter so
-- non-bridge traffic such as DroneCAN or gripper frames never hijacks active_can_dev)
local BRIDGE_RX_IDS = {
    [C.RX_HEALTH]           = true,
    [C.RX_ARM_THRUSTERS]    = true,
    [C.RX_DISARM_THRUSTERS] = true,
    [C.RX_CTRL_MANUAL]      = true,
    [C.RX_CTRL_STABILIZE]   = true,
    [C.RX_CTRL_DEPTH_HOLD]  = true,
    [C.RX_PARAM]            = true,
    [C.RX_TEST_MOTOR]       = true,
    [C.RX_IMU_CONFIG]       = true,
}

-- Drive CAN ID -> ArduSub flight mode lookup
local DRIVE_ID_TO_MODE = {
    [C.RX_CTRL_STABILIZE]  = 0,  -- STABILIZE
    [C.RX_CTRL_DEPTH_HOLD] = 2,  -- ALT_HOLD
    [C.RX_CTRL_MANUAL]     = 19, -- MANUAL
}

-- ==============================================================================
-- Channel Mapping & Caches
-- ==============================================================================
-- Payload bytes: [FB, LR, UD, Yaw, Pitch, Roll] -> ArduSub RCMAP channels
-- Matches ArduSub defaults: Pitch=1, Roll=2, Throttle=3, Yaw=4, Forward=5, Lateral=6
local control_channels = {5, 6, 3, 4, 1, 2}
local rc_channels_initialized = false
local rc_channels = {}

local function init_rc_channels()
    if rc_channels_initialized then return true end
    if param and param.get then
        local ch_fwd   = param:get('RCMAP_FORWARD')
        local ch_lat   = param:get('RCMAP_LATERAL')
        local ch_thr   = param:get('RCMAP_THROTTLE')
        local ch_yaw   = param:get('RCMAP_YAW')
        local ch_pitch = param:get('RCMAP_PITCH')
        local ch_roll  = param:get('RCMAP_ROLL')
        if ch_fwd and ch_lat and ch_thr and ch_yaw and ch_pitch and ch_roll then
            control_channels[1] = math.floor(ch_fwd)
            control_channels[2] = math.floor(ch_lat)
            control_channels[3] = math.floor(ch_thr)
            control_channels[4] = math.floor(ch_yaw)
            control_channels[5] = math.floor(ch_pitch)
            control_channels[6] = math.floor(ch_roll)
            rc_channels_initialized = true
            return true
        end
    end
    return false
end

local function get_rc_channel(ch_num)
    if not rc_channels[ch_num] then
        rc_channels[ch_num] = rc:get_channel(ch_num)
    end
    return rc_channels[ch_num]
end

-- Physical servo output channels for Motors 1..6 (0-indexed, k_motor1=33 .. k_motor6=38)
local motor_channels = {0, 1, 2, 3, 4, 5}

local function refresh_motor_channels()
    for i = 0, 5 do
        local found = (SRV_Channels and SRV_Channels.find_channel) and SRV_Channels:find_channel(33 + i)
        motor_channels[i + 1] = found or i
    end
end

-- Pre-allocated static buffers (zero heap allocations during streaming)
local rx_data          = {0, 0, 0, 0, 0, 0, 0, 0}
local tx_resp_single   = {0}
local tx_arm_resp      = {0, 0}    -- [ok (0/1), actual_mode]
local tx_health_status = {0, 0, 0} -- [marker (1=probe/2=ping), armed (0/1), mode]
local axis_gains       = {100, 100, 100, 100, 100, 100} -- [FB, LR, UD, Yaw, Pitch, Roll] in %

-- Generic Parameter Protocol state & pre-allocated TX/RX buffers (CAN ID 120 -> 121)
local param_io = {
    seq      = -1,
    name_len = 0,
    name_buf = {},
    tx_resp  = {0, 0, 0, 0, 0, 0}, -- [seq, status, float32_le (4 B)]
}

-- AHRS IMU telemetry streaming state & pre-allocated zero-GC TX buffers
local imu = {
    rate_hz     = 0,
    interval_ms = 0,
    mask        = C.IMU_MASK_ALL,
    last_tx_ms  = 0,
    buf_cfg     = {0, C.IMU_MASK_ALL},
    buf_att     = {0, 0, 0, 0, 0, 0, 0}, -- [roll_i16, pitch_i16, yaw_i16, status_u8]
    buf_gyro    = {0, 0, 0, 0, 0, 0},    -- [gx_i16, gy_i16, gz_i16]
    buf_accel   = {0, 0, 0, 0, 0, 0},    -- [ax_i16, ay_i16, az_i16]
}

-- Load persisted per-axis gains from SCR_USER1..SCR_USER6 (stored as gain + 1 in 1..101; 0 = unset -> 100%)
local function init_axis_gains()
    if param and param.get then
        for i = 1, C.CONTROL_DLC do
            local v = param:get("SCR_USER" .. tostring(i))
            if v and v >= 1 and v <= 101 then
                axis_gains[i] = math.floor(v) - 1
            else
                axis_gains[i] = 100
            end
        end
    end
end

-- ==============================================================================
-- Time Helpers & Grouped Runtime State
-- ==============================================================================
local function now_ms()
    local m = millis()
    if type(m) == "number" then
        return math.floor(m)
    elseif m and m.toint then
        return m:toint()
    end
    return 0
end

-- Safe 32-bit unsigned elapsed time calculation
local function elapsed_ms(now, since)
    local diff = now - since
    if diff < 0 then
        diff = diff + 0x100000000
    end
    return diff
end

local max_speed_percent = 100

-- Load persisted global speed limit from MOT_PWM_MIN / MOT_PWM_MAX (symmetric around 1500 us)
local function init_speed_limit()
    if param and param.get then
        local pwm_max = param:get("MOT_PWM_MAX")
        local pwm_min = param:get("MOT_PWM_MIN")
        if pwm_max and pwm_max >= 1500 and pwm_max <= 1900 then
            if pwm_max <= 1501 and (not pwm_min or pwm_min >= 1499) then
                max_speed_percent = 0
            else
                max_speed_percent = math.max(0, math.min(100, math.floor(((pwm_max - 1500) / 400.0) * 100.0 + 0.5)))
            end
        else
            max_speed_percent = 100
        end
    end
end

local boot_now = now_ms()

local failsafe = {
    last_ctrl_ms          = boot_now,
    last_rx_ms            = boot_now,
    last_override_ms      = 0,
    watchdog_tripped      = true,
    watchdog_warned       = false,
    last_heartbeat_tx_ms  = 0,
    missed_heartbeats     = 0,
    heartbeat_awaiting    = false,
    auto_surface_active    = false,
    auto_surface_start_ms  = 0,
    surface_disarm_tried   = false,
    last_disarm_retry_ms   = 0,
    was_armed              = false,
    last_mode_change_ms    = 0,
    last_requested_mode    = -1,
}

local motor_test = {
    active     = false,
    start_ms   = 0,
    dur_ms     = 0,
    saved_mode = 0,
    was_armed  = false,
}

-- ==============================================================================
-- CAN TX Helpers
-- ==============================================================================
local function raw_write_frame(dev, frame, id, payload, len)
    frame:id(uint32_t and uint32_t(id) or id)
    for i = 1, len do
        frame:data(i - 1, payload[i])
    end
    frame:dlc(len)
    return dev:write_frame(frame, C.CAN_TX_TIMEOUT_US)
end

local function send_can(id, payload)
    local len = payload and #payload or 0
    if len > 8 then return false end

    local dev = active_can_dev or can_dev1 or can_dev2
    if not dev then return false end

    if not tx_frame then
        local ok, f = pcall(CANFrame)
        if not ok or not f then return false end
        tx_frame = f
    end

    local ok, result = pcall(raw_write_frame, dev, tx_frame, id, payload, len)
    return ok and result ~= false
end

local function send_u8(id, val)
    tx_resp_single[1] = val
    return send_can(id, tx_resp_single)
end

local function send_arm_resp(ok_flag)
    tx_arm_resp[1] = ok_flag and 1 or 0
    tx_arm_resp[2] = math.floor(vehicle:get_mode() or 0)
    return send_can(C.TX_ARM_THRUSTERS, tx_arm_resp)
end

local function send_health_status(marker)
    tx_health_status[1] = marker
    -- Hide transient arming during disarmed bench motor tests so the GUI does not
    -- latch IsArmed = true and start streaming 50 Hz drive frames.
    if motor_test.active and not motor_test.was_armed then
        tx_health_status[2] = 0
        tx_health_status[3] = math.floor(motor_test.saved_mode or 0)
    else
        tx_health_status[2] = arming:is_armed() and 1 or 0
        tx_health_status[3] = math.floor(vehicle:get_mode() or 0)
    end
    return send_can(C.TX_HEALTH, tx_health_status)
end

-- ==============================================================================
-- ArduSub Control & Safety Helpers
-- ==============================================================================
local function safe_set_mode(mode)
    pcall(vehicle.set_mode, vehicle, mode)
end

local function safe_disarm()
    pcall(arming.disarm, arming)
end

local function safe_arm()
    pcall(arming.arm, arming)
end

local function reset_armed_timers(now)
    failsafe.last_ctrl_ms         = now
    failsafe.last_heartbeat_tx_ms = now
    failsafe.missed_heartbeats    = 0
    failsafe.heartbeat_awaiting   = false
    failsafe.auto_surface_active  = false
    failsafe.surface_disarm_tried = false
    failsafe.watchdog_tripped     = false
    failsafe.watchdog_warned      = false
end

local function reset_disarmed_state()
    failsafe.was_armed            = false
    failsafe.watchdog_tripped     = true
    failsafe.watchdog_warned      = false
    failsafe.auto_surface_active  = false
    failsafe.surface_disarm_tried = false
    failsafe.missed_heartbeats    = 0
    failsafe.heartbeat_awaiting   = false
end

local function request_mode_throttled(target_mode, now)
    if target_mode ~= vehicle:get_mode() then
        if target_mode ~= failsafe.last_requested_mode
           or elapsed_ms(now, failsafe.last_mode_change_ms) >= C.MODE_RETRY_INTERVAL_MS then
            failsafe.last_requested_mode = target_mode
            failsafe.last_mode_change_ms = now
            safe_set_mode(target_mode)
        end
    else
        failsafe.last_requested_mode = target_mode
    end
end

local function set_override(channel, pwm)
    local ch = get_rc_channel(channel)
    if ch then
        ch:set_override(pwm)
    end
end

local function neutralize_controls()
    for i = 1, C.CONTROL_DLC do
        set_override(control_channels[i], 1500)
    end
end

local function clear_control_overrides()
    for i = 1, C.CONTROL_DLC do
        set_override(control_channels[i], 0)
    end
end

-- Unified disarm + override cleanup (returns true if vehicle is confirmed disarmed)
local function disarm_and_cleanup()
    neutralize_controls()
    safe_disarm()
    if not arming:is_armed() then
        clear_control_overrides()
        reset_disarmed_state()
        return true
    end
    neutralize_controls()
    return false
end

-- Apply gentle upward heave (~1550 us physical ESC PWM) in STABILIZE mode while keeping
-- other axes neutral. Compensates for max_speed_percent (MOT_PWM_MIN/MAX) so low speed
-- limits do not scale auto-surface heave into the ESC deadband (stays 1500 us at 0%).
local function apply_surface_controls()
    init_rc_channels()
    local heave_pwm = 1500
    if max_speed_percent > 0 then
        local delta = C.SURFACE_THROTTLE_PWM - 1500
        local compensated = math.floor(1500 + (delta * 100.0 / max_speed_percent) + 0.5)
        heave_pwm = math.min(1900, math.max(C.SURFACE_THROTTLE_PWM, compensated))
    end
    for i = 1, C.CONTROL_DLC do
        set_override(control_channels[i], (i == 3) and heave_pwm or 1500)
    end
end

-- Record valid communication from topside PC and cancel auto-surface if active
local function on_topside_activity(now)
    failsafe.last_rx_ms = now
    failsafe.heartbeat_awaiting = false
    failsafe.missed_heartbeats = 0
    if failsafe.auto_surface_active then
        failsafe.auto_surface_active = false
        failsafe.surface_disarm_tried = false
        neutralize_controls()
        failsafe.last_override_ms = now
        gcs:send_text(6, "CAN failsafe: link restored, auto-surface cancelled")
    end
end

-- Convert 0..255 byte value to 1100..1900 PWM (126..129 -> 1500 neutral), scaled by scale_pct (0..100).
local function byte_to_pwm(value, scale_pct)
    if max_speed_percent == 0 or not value or (value >= 126 and value <= 129) then
        return 1500
    end
    local clamped = math.max(0, math.min(255, value))
    local norm = (clamped / 127.5) - 1.0
    local scale = (scale_pct or 100) / 100.0
    return math.floor(1500 + (norm * 400 * scale) + 0.5)
end

local function handle_controller_values(data, now)
    init_rc_channels()
    for i = 1, C.CONTROL_DLC do
        set_override(control_channels[i], byte_to_pwm(data[i], axis_gains[i]))
    end
    failsafe.last_ctrl_ms = now
    failsafe.watchdog_tripped = false
    failsafe.watchdog_warned = false
end

-- ==============================================================================
-- Direct Bench Motor Test (CAN ID 170 -> 171)
-- ==============================================================================
local function neutralize_motor_outputs()
    for channel = 0, 5 do
        pcall(SRV_Channels.set_output_pwm_chan_timeout, SRV_Channels, motor_channels[channel + 1], 1500, 50)
    end
end

local function cancel_motor_test()
    if not motor_test.active then return end
    motor_test.active = false
    neutralize_motor_outputs()
    safe_set_mode(motor_test.saved_mode)
    failsafe.last_requested_mode = -1
end

local function end_motor_test(now)
    motor_test.active = false
    neutralize_motor_outputs()
    failsafe.last_requested_mode = -1

    if not motor_test.was_armed then
        disarm_and_cleanup()
        safe_set_mode(motor_test.saved_mode)
    else
        reset_armed_timers(now)
        safe_set_mode(motor_test.saved_mode)
        neutralize_controls()
        failsafe.last_override_ms = now
    end

    send_u8(C.TX_TEST_MOTOR, 1)
    gcs:send_text(6, "CAN bridge: motor test complete")
end

-- Applies MOT_1..6_DIRECTION so bench tests match flight spin direction
local function apply_motor_test_outputs(data, duration_ms)
    for channel = 0, 5 do
        local pwm = byte_to_pwm(data[channel + 1], max_speed_percent)
        if pwm ~= 1500 and param and param.get then
            local dir = param:get("MOT_" .. tostring(channel + 1) .. "_DIRECTION")
            if dir and dir < 0 then
                pwm = 3000 - pwm
            end
        end
        SRV_Channels:set_output_pwm_chan_timeout(motor_channels[channel + 1], pwm, duration_ms + 50)
    end
end

local function fail_motor_test(msg, needs_disarm)
    if needs_disarm then
        neutralize_motor_outputs()
        if not motor_test.was_armed then
            disarm_and_cleanup()
        end
    elseif not motor_test.was_armed then
        clear_control_overrides()
    end
    safe_set_mode(motor_test.saved_mode)
    gcs:send_text(3, msg)
    send_u8(C.TX_TEST_MOTOR, 0)
end

local function handle_motor_test(data, now)
    if motor_test.active then
        gcs:send_text(4, "CAN bridge: motor test already active")
        send_u8(C.TX_TEST_MOTOR, 0)
        return
    end

    local duration_ms = data[7] * 10
    if duration_ms < 10 or duration_ms > C.MAX_MOTOR_TEST_MS then
        gcs:send_text(3, "CAN bridge: motor test duration invalid")
        send_u8(C.TX_TEST_MOTOR, 0)
        return
    end

    refresh_motor_channels()
    motor_test.was_armed  = arming:is_armed()
    motor_test.saved_mode = vehicle:get_mode() or 0

    neutralize_controls()
    safe_set_mode(19) -- MANUAL so IMU attitude controller does not fight the bench test
    if vehicle:get_mode() ~= 19 then
        fail_motor_test("CAN bridge: motor test failed to enter MANUAL mode", false)
        return
    end

    if not motor_test.was_armed then
        safe_arm()
    end
    if not arming:is_armed() then
        fail_motor_test("CAN bridge: motor test arm failed", false)
        return
    end

    local ok = pcall(apply_motor_test_outputs, data, duration_ms)
    if ok then
        motor_test.active   = true
        motor_test.start_ms = now
        motor_test.dur_ms   = duration_ms
    else
        fail_motor_test("CAN bridge: motor test output failed", true)
    end
end

-- ==============================================================================
-- Unified Generic ArduSub Parameter Protocol (CAN ID 120 -> 121)
-- ==============================================================================
-- Chunked TX (GUI -> Pixhawk, ID 120):
--   Header byte 1: (seq << 4) | ftype, where seq in 0..15, ftype in 0..3
--   ftype 0..2: Name chunks (7 ASCII bytes each, up to 16 chars)
--   ftype 3: Execute
--     GET (2 B): [hdr, name_len]
--     SET (7 B): [hdr, name_len, save_flag (0=RAM, 1=Flash), float32_le (4 B)]
-- Reply (Pixhawk -> GUI, ID 121, 6 B): [seq, status, float32_le (4 B)]
function param_io.send_reply(seq, status, val)
    param_io.tx_resp[1] = seq
    local ok_p, b = pcall(string.pack, "<f", val or 0.0)
    if ok_p and b and #b == 4 then
        param_io.tx_resp[2] = status
        param_io.tx_resp[3], param_io.tx_resp[4], param_io.tx_resp[5], param_io.tx_resp[6] = string.byte(b, 1, 4)
    else
        param_io.tx_resp[2] = C.PARAM_INVALID_VALUE
        param_io.tx_resp[3], param_io.tx_resp[4], param_io.tx_resp[5], param_io.tx_resp[6] = 0, 0, 0, 0
    end
    send_can(C.TX_PARAM, param_io.tx_resp)
end

function param_io.refresh_caches(name)
    if name == "MOT_PWM_MIN" or name == "MOT_PWM_MAX" then
        init_speed_limit()
    elseif name:match("^SCR_USER[1-6]$") then
        init_axis_gains()
    elseif name:match("^SERVO%d+_FUNCTION$") then
        refresh_motor_channels()
    elseif name:match("^RCMAP_") then
        rc_channels_initialized = false
        init_rc_channels()
    end
end

local ARMED_PROTECTED_PATTERNS = {
    "^MOT_%d+_DIRECTION$",
    "^SERVO%d+_FUNCTION$",
    "^SERVO%d+_REVERSED$",
    "^RCMAP_",
    "^FRAME_CONFIG$",
    "^AHRS_ORIENTATION$",
    "^CUST_ROT",
}

local function is_armed_protected_param(name)
    for i = 1, #ARMED_PROTECTED_PATTERNS do
        if name:match(ARMED_PROTECTED_PATTERNS[i]) then
            return true
        end
    end
    return false
end

function param_io.handle(data, dlc)
    if dlc < 1 then
        param_io.send_reply(0, C.PARAM_INVALID_VALUE, 0.0)
        return
    end

    local hdr   = math.floor(data[1] or 0)
    local seq   = math.floor(hdr / 16) % 16
    local ftype = hdr % 16

    -- Name chunks (ftype 0, 1, 2)
    if ftype <= 2 then
        local offset = ftype * 7
        if ftype == 0 or (param_io.seq == seq and param_io.name_len == offset) then
            local count = math.min(7, C.PARAM_MAX_NAME_LEN - offset, dlc - 1)
            param_io.seq = seq
            for i = 1, count do
                param_io.name_buf[offset + i] = data[i + 1]
            end
            param_io.name_len = offset + count
        else
            param_io.seq = -1
        end
        return
    elseif ftype ~= 3 then
        param_io.send_reply(seq, C.PARAM_INVALID_VALUE, 0.0)
        return
    end

    -- Execute frame (ftype == 3)
    if dlc ~= 2 and dlc ~= 7 then
        param_io.seq = -1
        param_io.send_reply(seq, C.PARAM_INVALID_VALUE, 0.0)
        return
    end

    local expected_len = math.floor(data[2] or 0)
    if param_io.seq ~= seq or expected_len < 1 or expected_len > C.PARAM_MAX_NAME_LEN
       or param_io.name_len ~= expected_len then
        param_io.seq = -1
        param_io.send_reply(seq, C.PARAM_INCOMPLETE, 0.0)
        return
    end

    local name = string.char(table.unpack(param_io.name_buf, 1, expected_len))
    param_io.seq = -1

    if not param or not param.get then
        param_io.send_reply(seq, C.PARAM_NOT_FOUND, 0.0)
        return
    end

    local cur = param:get(name)
    if cur == nil then
        param_io.send_reply(seq, C.PARAM_NOT_FOUND, 0.0)
        return
    end

    -- GET (2 bytes)
    if dlc == 2 then
        param_io.send_reply(seq, C.PARAM_OK, cur)
        return
    end

    -- SET (7 bytes): armed guard on motor direction, servo outputs, RC map, frame & board orientation
    if arming:is_armed() and is_armed_protected_param(name) then
        gcs:send_text(4, "CAN bridge: disarm before changing " .. name)
        param_io.send_reply(seq, C.PARAM_DISARM_REQUIRED, cur)
        return
    end

    local save_flag = data[3] or 1
    local packed = string.char(data[4], data[5], data[6], data[7])
    local ok_u, val = pcall(string.unpack, "<f", packed)
    if not ok_u or type(val) ~= "number" or val ~= val or val == math.huge or val == -math.huge then
        gcs:send_text(4, "CAN bridge: rejected param " .. name .. " (invalid float)")
        param_io.send_reply(seq, C.PARAM_INVALID_VALUE, cur)
        return
    end

    local write_fn = (save_flag ~= 0 and param.set_and_save) or param.set
    if not write_fn then
        param_io.send_reply(seq, C.PARAM_WRITE_FAILED, cur)
        return
    end

    local ok_w, res = pcall(write_fn, param, name, val)
    if not ok_w or res == false then
        gcs:send_text(3, "CAN bridge: failed to write param " .. name)
        param_io.send_reply(seq, C.PARAM_WRITE_FAILED, cur)
        return
    end

    param_io.refresh_caches(name)
    local updated = param:get(name)
    param_io.send_reply(seq, C.PARAM_OK, updated ~= nil and updated or val)
end

-- ==============================================================================
-- External Water Barometer Ingestion from Jetson (CAN ID 185)
-- ==============================================================================
-- Payload (7 B LE): [depth_cm_i16, press_dmbar_u16, temp_cC_i16, status_u8]
-- Pushes pressure (Pa) and temperature (C) into AP_Baro_Scripting (BARO_TYPE_WATER)
-- so ArduSub EKF3 and native ALT_HOLD (mode 2) run directly on MS5837-02BA01 data.
local function handle_baro_depth_frame(frame)
    if frame:dlc() < 7 then return end
    local status = frame:data(6)
    if (status % 2) ~= 1 then return end -- ignore unhealthy sensor frames

    local press_dmbar = frame:data(2) + frame:data(3) * 256
    if press_dmbar < C.BARO_MIN_DMBAR or press_dmbar > C.BARO_MAX_DMBAR then
        return
    end

    local temp_cc = frame:data(4) + frame:data(5) * 256
    if temp_cc >= 32768 then temp_cc = temp_cc - 65536 end
    if temp_cc < C.BARO_MIN_TEMP_CC or temp_cc > C.BARO_MAX_TEMP_CC then
        return
    end

    if baro and baro.handle_external_water then
        pcall(baro.handle_external_water, baro, press_dmbar * 10.0, temp_cc / 100.0)
    end
end

-- ==============================================================================
-- AHRS IMU Telemetry Streaming (Attitude, Gyro, Accel)
-- ==============================================================================
function imu.write_i16_le(buf, idx, val)
    if type(val) ~= "number" or val ~= val then val = 0 end
    local v = math.floor(val + (val >= 0 and 0.5 or -0.5))
    if v > 32767 then v = 32767 elseif v < -32768 then v = -32768 end
    if v < 0 then v = v + 65536 end
    buf[idx]     = v % 256
    buf[idx + 1] = math.floor(v / 256)
end

function imu.read_angle_deg(rad_fn, legacy_fn)
    local fn = rad_fn or legacy_fn
    if not fn then return 0 end
    local v = fn(ahrs)
    if type(v) ~= "number" or v ~= v then return 0 end
    return v * C.RAD_TO_DEG
end

function imu.send_telemetry()
    if not ahrs then return end
    local mask = imu.mask

    -- Attitude (ID 182): [roll_i16, pitch_i16, yaw_i16, status_u8] (deg * 100)
    if (mask % 2) == 1 then
        local roll_deg  = imu.read_angle_deg(ahrs.get_roll_rad, ahrs.get_roll)
        local pitch_deg = imu.read_angle_deg(ahrs.get_pitch_rad, ahrs.get_pitch)
        local yaw_deg   = imu.read_angle_deg(ahrs.get_yaw_rad, ahrs.get_yaw)
        while yaw_deg > 180.0 do yaw_deg = yaw_deg - 360.0 end
        while yaw_deg < -180.0 do yaw_deg = yaw_deg + 360.0 end
        local healthy = ahrs.healthy and ahrs:healthy() or false
        imu.write_i16_le(imu.buf_att, 1, roll_deg * 100.0)
        imu.write_i16_le(imu.buf_att, 3, pitch_deg * 100.0)
        imu.write_i16_le(imu.buf_att, 5, yaw_deg * 100.0)
        imu.buf_att[7] = healthy and 1 or 0
        send_can(C.TX_IMU_ATT, imu.buf_att)
    end

    -- Gyroscope (ID 183): [gx_i16, gy_i16, gz_i16] (deg/s * 100)
    if (math.floor(mask / 2) % 2) == 1 and ahrs.get_gyro then
        local g = ahrs:get_gyro()
        if g then
            imu.write_i16_le(imu.buf_gyro, 1, g:x() * C.RAD_TO_DEG * 100.0)
            imu.write_i16_le(imu.buf_gyro, 3, g:y() * C.RAD_TO_DEG * 100.0)
            imu.write_i16_le(imu.buf_gyro, 5, g:z() * C.RAD_TO_DEG * 100.0)
            send_can(C.TX_IMU_GYRO, imu.buf_gyro)
        end
    end

    -- Accelerometer (ID 184): [ax_i16, ay_i16, az_i16] (m/s^2 * 100)
    if (math.floor(mask / 4) % 2) == 1 and ahrs.get_accel then
        local a = ahrs:get_accel()
        if a then
            imu.write_i16_le(imu.buf_accel, 1, a:x() * 100.0)
            imu.write_i16_le(imu.buf_accel, 3, a:y() * 100.0)
            imu.write_i16_le(imu.buf_accel, 5, a:z() * 100.0)
            send_can(C.TX_IMU_ACCEL, imu.buf_accel)
        end
    end
end

-- Get/Set AHRS IMU telemetry stream config (ID 180 -> 181)
function imu.handle_config(data, dlc, now)
    if dlc >= 1 then
        local rate = math.max(0, math.min(C.IMU_MAX_RATE_HZ, math.floor(data[1] or 0)))
        imu.rate_hz = rate
        imu.interval_ms = (rate > 0) and math.floor(1000 / rate) or 0
        if dlc >= 2 then
            imu.mask = math.floor(data[2] or C.IMU_MASK_ALL) % 8
        end
        if imu.interval_ms > 0 then
            imu.last_tx_ms = (now >= imu.interval_ms) and (now - imu.interval_ms) or 0
        end
    end
    imu.buf_cfg[1] = imu.rate_hz
    imu.buf_cfg[2] = imu.mask
    send_can(C.TX_IMU_CONFIG, imu.buf_cfg)
end

-- ==============================================================================
-- Frame Handlers & Dispatcher
-- ==============================================================================
local function handle_arm(data, dlc, now)
    if motor_test.active then
        gcs:send_text(4, "CAN bridge: cannot arm while motor test active")
        send_arm_resp(false)
        return
    end
    neutralize_controls()
    failsafe.last_requested_mode = -1
    if dlc >= 1 then
        local req_mode = data[1]
        if req_mode == 0 or req_mode == 2 or req_mode == 19 then
            safe_set_mode(req_mode)
        end
    else
        local mode = vehicle:get_mode()
        if not mode or mode == 19 then
            safe_set_mode(0)
        end
    end
    safe_arm()

    local armed = arming:is_armed()
    if armed then
        reset_armed_timers(now)
        failsafe.was_armed = true
        gcs:send_text(6, "CAN bridge: armed in mode " .. tostring(vehicle:get_mode()))
    else
        clear_control_overrides()
        gcs:send_text(3, "CAN bridge: arming rejected (check ARMING_SKIPCHK & safety)")
    end
    send_arm_resp(armed)
end

local function handle_disarm()
    cancel_motor_test()
    local disarmed = disarm_and_cleanup()
    failsafe.watchdog_tripped = true
    send_u8(C.TX_DISARM_THRUSTERS, disarmed and 1 or 0)
    gcs:send_text(disarmed and 6 or 3, disarmed and "CAN bridge: disarmed" or "CAN bridge: disarm failed")
end

local function handle_drive(rx_id, data, dlc, now)
    if motor_test.active then return end
    request_mode_throttled(DRIVE_ID_TO_MODE[rx_id], now)
    if dlc >= C.CONTROL_DLC and arming:is_armed() then
        handle_controller_values(data, now)
    end
end

local function handle_frame(frame, dev, now)
    -- Filter out extended 29-bit frames (DroneCAN traffic), error frames, and RTRs
    if frame:isExtended() or frame:isErrorFrame() or frame:isRemoteTransmissionRequest() then
        return
    end

    local rx_id = frame:id_signed()
    -- Onboard Jetson MS5837-02BA01 depth/pressure broadcast (ID 185):
    -- Handled BEFORE topside port latching / watchdog reset so onboard CAN traffic
    -- never hijacks active_can_dev or masks a lost topside tether.
    if rx_id == C.RX_BARO_DEPTH then
        handle_baro_depth_frame(frame)
        return
    end

    if rx_id < 0 or rx_id > 0x7FF or not BRIDGE_RX_IDS[rx_id] then
        return
    end

    active_can_dev = dev
    on_topside_activity(now)

    local dlc = frame:dlc()
    if dlc > 8 then dlc = 8 end
    for i = 0, dlc - 1 do
        rx_data[i + 1] = frame:data(i)
    end

    if rx_id == C.RX_HEALTH then
        if dlc == 0 or rx_data[1] ~= C.HEALTH_ROV_PING then
            send_health_status(C.HEALTH_GUI_PROBE)
        end
    elseif rx_id == C.RX_ARM_THRUSTERS then
        handle_arm(rx_data, dlc, now)
    elseif rx_id == C.RX_DISARM_THRUSTERS then
        handle_disarm()
    elseif DRIVE_ID_TO_MODE[rx_id] ~= nil then
        handle_drive(rx_id, rx_data, dlc, now)
    elseif rx_id == C.RX_PARAM then
        param_io.handle(rx_data, dlc)
    elseif rx_id == C.RX_TEST_MOTOR then
        if dlc == C.MOTOR_TEST_DLC then
            handle_motor_test(rx_data, now)
        else
            gcs:send_text(3, "CAN bridge: motor test payload must be 7 bytes")
            send_u8(C.TX_TEST_MOTOR, 0)
        end
    elseif rx_id == C.RX_IMU_CONFIG then
        imu.handle_config(rx_data, dlc, now)
    end
end

local function drain_device(dev, now)
    if not dev then return end
    local count = 0
    while count < C.MAX_FRAMES_PER_DEVICE do
        local frame = dev:read_frame()
        if not frame then break end
        count = count + 1
        local ok, err = pcall(handle_frame, frame, dev, now)
        if not ok then
            gcs:send_text(3, "CAN frame error: " .. tostring(err))
        end
    end
end

-- ==============================================================================
-- Main Script Loop
-- ==============================================================================
local function update_body()
    -- Lazy initialization of CAN scripting devices (supports both CAN1 and CAN2)
    if not can_dev1 and not can_dev2 then
        local ok1, d1 = pcall(CAN.get_device, CAN, C.CAN_BUFFER_SIZE)
        local ok2, d2 = pcall(CAN.get_device2, CAN, C.CAN_BUFFER_SIZE)
        if ok1 then can_dev1 = d1 end
        if ok2 then can_dev2 = d2 end
        if not can_dev1 and not can_dev2 then
            return 1000
        end
        refresh_motor_channels()
        init_rc_channels()
        init_axis_gains()
        init_speed_limit()
        local ports_str = (can_dev1 and "CAN1 " or "") .. (can_dev2 and "CAN2" or "")
        gcs:send_text(6, "CAN bridge: driver ready on " .. ports_str .. "(buffer " .. tostring(C.CAN_BUFFER_SIZE) .. ")")
    end

    local now = now_ms()

    -- Check if active direct motor test has completed
    if motor_test.active and elapsed_ms(now, motor_test.start_ms) >= motor_test.dur_ms then
        end_motor_test(now)
    end

    -- Drain incoming CAN frames from both drivers
    drain_device(can_dev1, now)
    drain_device(can_dev2, now)

    -- Periodic AHRS IMU Telemetry Stream (paused during motor tests, auto-surface, or topside idle)
    if imu.interval_ms > 0 and imu.mask > 0 and active_can_dev
       and not motor_test.active and not failsafe.auto_surface_active then
        if elapsed_ms(now, failsafe.last_rx_ms) < C.IMU_IDLE_TIMEOUT_MS
           and elapsed_ms(now, imu.last_tx_ms) >= imu.interval_ms then
            imu.last_tx_ms = now
            pcall(imu.send_telemetry)
        end
    end

    -- Safety Watchdog, Periodic Topside Heartbeat & Auto-Surface Failsafe
    local is_armed = arming:is_armed()
    if is_armed then
        if not failsafe.was_armed then
            failsafe.was_armed = true
            reset_armed_timers(now)
        end
        if not motor_test.active then
            -- 1. Pilot Input Watchdog (500 ms)
            if not failsafe.watchdog_tripped and elapsed_ms(now, failsafe.last_ctrl_ms) > C.WATCHDOG_TIMEOUT_MS then
                failsafe.watchdog_tripped = true
                if not failsafe.auto_surface_active then
                    neutralize_controls()
                    failsafe.last_override_ms = now
                end
                if not failsafe.watchdog_warned then
                    failsafe.watchdog_warned = true
                    gcs:send_text(4, "CAN watchdog: pilot timeout, controls neutralized")
                end
            end

            -- 2. Periodic Topside Heartbeat Ping (2000 ms) & Missed-Ping Counter
            if elapsed_ms(now, failsafe.last_heartbeat_tx_ms) >= C.HEARTBEAT_INTERVAL_MS then
                if failsafe.heartbeat_awaiting then
                    failsafe.missed_heartbeats = failsafe.missed_heartbeats + 1
                    if failsafe.missed_heartbeats >= C.MAX_MISSED_HEARTBEATS and not failsafe.auto_surface_active then
                        failsafe.auto_surface_active = true
                        failsafe.auto_surface_start_ms = now
                        failsafe.surface_disarm_tried = false
                        failsafe.last_requested_mode = 0
                        failsafe.last_mode_change_ms = now
                        safe_set_mode(0) -- STABILIZE to keep level while surfacing
                        apply_surface_controls()
                        failsafe.last_override_ms = now
                        gcs:send_text(4, "CAN failsafe: link lost (" .. tostring(failsafe.missed_heartbeats) .. " missed pings), auto-surfacing")
                    end
                end
                send_health_status(C.HEALTH_ROV_PING)
                failsafe.heartbeat_awaiting = true
                failsafe.last_heartbeat_tx_ms = now
            end

            -- 3. Failsafe Output (Auto-Surface or Neutral Hold; refreshed every OVERRIDE_REFRESH_MS)
            if failsafe.auto_surface_active then
                if elapsed_ms(now, failsafe.auto_surface_start_ms) >= C.MAX_SURFACE_DURATION_MS then
                    if not failsafe.surface_disarm_tried
                       or elapsed_ms(now, failsafe.last_disarm_retry_ms) >= C.DISARM_RETRY_INTERVAL_MS then
                        failsafe.surface_disarm_tried = true
                        failsafe.last_disarm_retry_ms = now
                        failsafe.last_override_ms = now
                        if disarm_and_cleanup() then
                            gcs:send_text(4, "CAN failsafe: auto-surface max duration reached, disarmed")
                        else
                            gcs:send_text(3, "CAN failsafe: auto-surface disarm failed, retrying (controls neutralized)")
                        end
                    elseif elapsed_ms(now, failsafe.last_override_ms) >= C.OVERRIDE_REFRESH_MS then
                        neutralize_controls()
                        failsafe.last_override_ms = now
                    end
                else
                    request_mode_throttled(0, now)
                    if elapsed_ms(now, failsafe.last_override_ms) >= C.OVERRIDE_REFRESH_MS then
                        apply_surface_controls()
                        failsafe.last_override_ms = now
                    end
                end
            elseif failsafe.watchdog_tripped then
                if elapsed_ms(now, failsafe.last_override_ms) >= C.OVERRIDE_REFRESH_MS then
                    neutralize_controls()
                    failsafe.last_override_ms = now
                end
            end
        end
    else
        -- External disarm cleanup (e.g. from GCS or ArduSub failsafe)
        if failsafe.was_armed or motor_test.active then
            cancel_motor_test()
            clear_control_overrides()
            reset_disarmed_state()
        end
    end

    return C.CYCLE_TIME_MS
end

-- Protected top-level runner
function update()
    local ok, delay = pcall(update_body)
    if not ok then
        gcs:send_text(3, "CAN bridge error: " .. tostring(delay))
        pcall(neutralize_controls)
        return update, 1000
    end
    return update, delay
end

gcs:send_text(6, string.format("%s v%s loaded", SCRIPT_NAME, SCRIPT_VERSION))
return update()
