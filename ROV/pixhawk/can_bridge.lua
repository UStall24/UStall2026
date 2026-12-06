-- /APM/scripts/can_bridge.lua
-- ==============================================================================
-- ArduSub Raw CAN-to-RC Bridge & Command Translation Layer
-- Target: Pixhawk 4 running ArduSub v4.7.2+
-- Project: UStall ROV 2026
-- ==============================================================================
--
-- PURPOSE:
--   Translates raw CAN frames from the topside PC GUI (via USB-CAN adapter)
--   into ArduSub RC channel overrides, motor test commands, and arm/disarm actions.
--   Enables closed-loop attitude stabilization (STABILIZE) and depth hold (ALT_HOLD)
--   directly inside ArduSub while keeping topside CAN protocol 100% backwards-compatible.
--
-- REQUIRED ARDUSUB PARAMETERS (Set in QGroundControl / Mission Planner):
--   SCR_ENABLE       = 1       (Enable Lua scripting)
--   SCR_HEAP_SIZE    = 102400  (Allocate 100 KB heap for Lua scripts)
--   CAN_P1_DRIVER    = 1       (Enable CAN Port 1)
--   CAN_D1_PROTOCOL  = 10      (Set CAN Driver 1 protocol to 10 = Scripting)
--   CAN_P1_BITRATE   = 125000  (Match USB-CAN adapter bitrate: 125000 bps)
--   CAN_P2_DRIVER    = 2       (Optional: Assign CAN Port 2 to Driver 2 for tether backup)
--   CAN_D2_PROTOCOL  = 12      (Optional: Set CAN Driver 2 protocol to 12 = Scripting2)
--   CAN_P2_BITRATE   = 125000  (Optional: CAN Port 2 bitrate: 125000 bps)
--   BRD_SAFETY_DEFLT = 0       (Disable Pixhawk physical safety switch button)
--   ARMING_SKIPCHK   = 1048062 (Skip pre-arm checks in ArduSub for bench testing, or -1 to skip all)
--   FLTMODE_CH       = 0       (Disable RC flight mode channel so overrides don't conflict)
--   FS_THR_ENABLE    = 0       (Disable throttle/radio failsafe when no physical RC receiver)
--   RC_OPTIONS       = 0       (Ensure bit 5 is 0 so RC overrides are NOT ignored)
--   RC_OVERRIDE_TIME = 3.0     (Timeout in seconds before ArduSub releases RC override)
--   MOT_SAFE_DISARM  = 0       (Output neutral 1500 us while disarmed so Blue Robotics Basic ESCs initialize at boot)
--
-- FLIGHT MODES (ArduSub):
--   0  = STABILIZE (Attitude stabilization via IMU: eliminates roll/pitch tipping and tether twist)
--   2  = ALT_HOLD  (Depth hold via external pressure sensor Bar30/MS5837)
--   19 = MANUAL    (Direct open-loop manual thrust, no sensor feedback)
--
-- ==============================================================================

local SCRIPT_NAME    = "ROV CAN bridge"
local SCRIPT_VERSION = "1.8"

-- CAN Driver handles (lazy initialized in update loop to prevent boot race conditions)
local can_dev1       = nil
local can_dev2       = nil
local active_can_dev = nil
local tx_frame       = nil

-- ==============================================================================
-- CAN Arbitration IDs & Safety Constants
-- (Grouped in a single table to stay well below ArduPilot Lua's 100-local limit)
-- ==============================================================================
local C = {
    CAN_BUFFER_SIZE        = 25,

    -- IDs received from PC Topside GUI (GUI -> Pixhawk)
    RX_HEALTH              = 40,
    RX_INIT_CONN           = 50,
    RX_INIT_THRUSTERS      = 60,
    RX_DEINIT_THRUST       = 70,
    RX_RESET_ERR           = 80,
    RX_CTRL_MANUAL         = 90,
    RX_CTRL_STABILIZE      = 100,
    RX_CTRL_DEPTH_HOLD     = 110,
    RX_PARAM               = 120,
    RX_UPDATE_CYCLE        = 160,
    RX_TEST_MOTOR          = 170,
    RX_IMU_CONFIG          = 180,

    -- IDs sent to PC Topside GUI (Pixhawk -> GUI)
    TX_HEALTH              = 41,
    TX_INIT_CONN           = 51,
    TX_INIT_THRUSTERS      = 61,
    TX_DEINIT_THRUST       = 71,
    TX_RESET_ERR           = 81,
    TX_PARAM               = 121,
    TX_UPDATE_CYCLE        = 161,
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
    IMU_MASK_ATT           = 1,
    IMU_MASK_GYRO          = 2,
    IMU_MASK_ACCEL         = 4,
    IMU_MASK_ALL           = 7,
    IMU_MAX_RATE_HZ        = 25,
    IMU_IDLE_TIMEOUT_MS    = 15000,
    RAD_TO_DEG             = 57.29577951308232,

    -- Timing & Safety Limits
    CONTROL_DLC            = 6,
    MOTOR_TEST_DLC         = 7,
    MAX_FRAMES_PER_DEVICE  = 25,
    WATCHDOG_TIMEOUT_MS    = 500,
    HEARTBEAT_INTERVAL_MS  = 2000,
    MAX_MISSED_HEARTBEATS  = 2,
    SURFACE_THROTTLE_PWM   = 1550,
    MAX_SURFACE_DURATION_MS= 30000,
    MAX_MOTOR_TEST_MS      = 2000,
    MIN_CYCLE_TIME_MS      = 5,
    MAX_CYCLE_TIME_MS      = 100,
    MODE_RETRY_INTERVAL_MS = 1000,
}

-- Recognized standard 11-bit RX IDs handled by this bridge (O(1) filter so
-- non-bridge traffic such as DroneCAN or gripper frames never hijacks active_can_dev)
local BRIDGE_RX_IDS = {
    [C.RX_HEALTH]          = true,
    [C.RX_INIT_CONN]       = true,
    [C.RX_INIT_THRUSTERS]  = true,
    [C.RX_DEINIT_THRUST]   = true,
    [C.RX_RESET_ERR]       = true,
    [C.RX_CTRL_MANUAL]     = true,
    [C.RX_CTRL_STABILIZE]  = true,
    [C.RX_CTRL_DEPTH_HOLD] = true,
    [C.RX_PARAM]           = true,
    [C.RX_UPDATE_CYCLE]    = true,
    [C.RX_TEST_MOTOR]      = true,
    [C.RX_IMU_CONFIG]      = true,
}

-- ==============================================================================
-- Channel Mapping: CAN Payload Bytes -> ArduSub RC Channels
-- ==============================================================================
-- In UStall GUI (ControllerHandlerViewModel.cs):
--   data[1] = Forward / Backward
--   data[2] = Left / Right (Lateral)
--   data[3] = Up / Down (Throttle / Heave)
--   data[4] = Yaw
--   data[5] = Pitch  (from ControllerMappings[4])
--   data[6] = Roll   (from ControllerMappings[5])
--
-- In ArduSub standard RC Channels (RCMAP defaults):
--   RC1 = Roll or Pitch depending on ArduSub parameter RCMAP_ROLL / RCMAP_PITCH
--   RC2 = Pitch or Roll
--   RC3 = Throttle (RCMAP_THROTTLE = 3)
--   RC4 = Yaw      (RCMAP_YAW = 4)
--   RC5 = Forward  (RCMAP_FORWARD = 5)
--   RC6 = Lateral  (RCMAP_LATERAL = 6)
--
-- This script dynamically queries ArduSub parameters on boot and auto-adapts!
-- Default fallback mapping:
--   data[1] (FB)      -> RC5
--   data[2] (LR)      -> RC6
--   data[3] (UD)      -> RC3
--   data[4] (Yaw)     -> RC4
--   data[5] (Pitch)   -> RC2
--   data[6] (Roll)    -> RC1
local control_channels = {5, 6, 3, 4, 2, 1}
local rc_channels_initialized = false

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
            control_channels = {
                math.floor(ch_fwd),
                math.floor(ch_lat),
                math.floor(ch_thr),
                math.floor(ch_yaw),
                math.floor(ch_pitch),
                math.floor(ch_roll)
            }
            rc_channels_initialized = true
            return true
        end
    end
    return false
end

-- Cache RC_Channel userdata to avoid per-tick memory allocations and GC spikes
local rc_channels = {}
local function get_rc_channel(ch_num)
    if not rc_channels[ch_num] then
        rc_channels[ch_num] = rc:get_channel(ch_num)
    end
    return rc_channels[ch_num]
end

-- Pre-cached physical servo output channels for Motors 1..6 (0-indexed)
-- Maps function k_motor1 (33) .. k_motor6 (38) to actual SERVO output index
local motor_channels = {0, 1, 2, 3, 4, 5}
local motor_channels_initialized = false

local function init_motor_channels()
    if motor_channels_initialized then return true end
    if SRV_Channels and SRV_Channels.find_channel then
        local any_found = false
        for i = 0, 5 do
            local found = SRV_Channels:find_channel(33 + i)
            if found then
                motor_channels[i + 1] = found
                any_found = true
            else
                motor_channels[i + 1] = i
            end
        end
        if any_found then
            motor_channels_initialized = true
            return true
        end
    end
    return false
end

-- Reusable static buffer for frame reception (zero heap allocations during streaming)
local rx_data = {0, 0, 0, 0, 0, 0, 0, 0}

-- Pre-allocated static response buffers (zero heap allocations during TX)
local tx_ack_payload  = {}
local tx_resp_single  = {0}
local tx_arm_resp     = {0, 0}    -- [ok (0/1), actual_mode]
local tx_health_status= {0, 0, 0} -- [marker (1=probe/2=ping), armed (0/1), mode]
local axis_gains      = {100, 100, 100, 100, 100, 100} -- [FB, LR, UD, Yaw, Pitch, Roll] in %

-- Generic Parameter Protocol state & pre-allocated TX/RX buffers (CAN ID 120 -> 121)
local param_io = {
    seq       = -1,
    name_len  = 0,
    name_buf  = {},
    tx_resp   = {0, 0, 0, 0, 0, 0}, -- [seq, status, float32_le (4 B)]
}

-- AHRS IMU telemetry streaming state & pre-allocated zero-GC TX buffers
local imu = {
    rate_hz     = 0,  -- 0 = disabled until enabled by topside via RX_IMU_CONFIG (180)
    interval_ms = 0,
    mask        = C.IMU_MASK_ALL,
    last_tx_ms  = 0,
    buf_cfg     = {0, C.IMU_MASK_ALL},
    buf_att     = {0, 0, 0, 0, 0, 0, 0}, -- [roll_i16, pitch_i16, yaw_i16, status_u8]
    buf_gyro    = {0, 0, 0, 0, 0, 0},    -- [gx_i16, gy_i16, gz_i16]
    buf_accel   = {0, 0, 0, 0, 0, 0},    -- [ax_i16, ay_i16, az_i16]
}

-- Load persisted per-axis gains from SCR_USER1..SCR_USER6 (stored as gain + 1 in 1..101; 0 = factory unset -> 100%)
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
-- Helper Functions & State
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

-- Safe elapsed time calculation avoiding 32-bit unsigned wrap-around issues
local function elapsed_ms(since)
    local now = now_ms()
    if now >= since then
        return now - since
    else
        -- Unsigned 32-bit millisecond counter wrap-around (approx every 49.7 days)
        return (now + 0x100000000 - since)
    end
end

local cycle_time_ms             = 10
local max_speed_percent         = 100

-- Load persisted global speed limit from MOT_PWM_MIN / MOT_PWM_MAX (symmetric around 1500 us)
local function init_speed_limit()
    if param and param.get then
        local pwm_max = param:get("MOT_PWM_MAX")
        local pwm_min = param:get("MOT_PWM_MIN")
        if pwm_max and pwm_max >= 1501 and pwm_max <= 1900 then
            if pwm_max <= 1501 and pwm_min and pwm_min >= 1499 then
                max_speed_percent = 0
            else
                max_speed_percent = math.max(0, math.min(100, math.floor(((pwm_max - 1500) / 400.0) * 100.0 + 0.5)))
            end
        else
            max_speed_percent = 100
        end
    end
end

-- Refresh cached motor_channels[] from live SRV_Channels and SERVO1..6_FUNCTION parameters (k_motor1=33 .. k_motor6=38)
local function refresh_motor_channels_from_params()
    if SRV_Channels and SRV_Channels.find_channel then
        for i = 0, 5 do
            local found = SRV_Channels:find_channel(33 + i)
            if found then
                motor_channels[i + 1] = found
                motor_channels_initialized = true
            else
                motor_channels[i + 1] = i
            end
        end
    else
        for i = 0, 5 do
            motor_channels[i + 1] = i
        end
    end
    if param and param.get then
        for port = 1, 6 do
            local fn = param:get("SERVO" .. tostring(port) .. "_FUNCTION")
            if fn and fn >= 33 and fn <= 38 then
                motor_channels[math.floor(fn) - 32] = port - 1
                motor_channels_initialized = true
            end
        end
    end
end

local last_ctrl_ms              = now_ms()
local last_rx_ms                = now_ms()
local watchdog_tripped          = true
local watchdog_warned           = false
local last_heartbeat_tx_ms      = 0
local missed_heartbeats         = 0
local heartbeat_awaiting        = false
local auto_surface_active       = false
local auto_surface_start_ms     = 0
local motor_test_active         = false
local motor_test_start_ms       = 0
local motor_test_dur_ms         = 0
local saved_mode_before_test    = 0
local was_armed_before_test     = false
local was_armed                 = false
local last_mode_change_ms       = 0
local last_requested_mode       = -1

local function to_uint32(val)
    if uint32_t then
        return uint32_t(val)
    end
    return val
end

-- File-scoped CAN frame writer helper (zero closure heap allocation)
local function raw_write_frame(dev, frame, id, payload, len)
    frame:id(to_uint32(id))
    for i = 1, len do
        frame:data(i - 1, payload[i])
    end
    frame:dlc(len)
    return dev:write_frame(frame, 5000)
end

-- Transmit standard 11-bit CAN frame (reuses tx_frame to avoid GC allocations)
local function send_can(id, payload)
    payload = payload or tx_ack_payload
    local len = #payload
    if len > 8 then
        return false
    end

    local dev = active_can_dev or can_dev1 or can_dev2
    if not dev then
        return false
    end

    if not tx_frame then
        local ok, f = pcall(CANFrame)
        if not ok or not f then return false end
        tx_frame = f
    end

    local ok, result = pcall(raw_write_frame, dev, tx_frame, id, payload, len)
    return ok and result ~= false
end

-- Transmit a 1-byte CAN response using the pre-allocated static buffer
local function send_u8(id, val)
    tx_resp_single[1] = val
    return send_can(id, tx_resp_single)
end

-- Transmit 2-byte arm response on TX_INIT_THRUSTERS (61): [ok (0/1), actual_mode]
local function send_arm_resp(ok_flag)
    tx_arm_resp[1] = ok_flag and 1 or 0
    tx_arm_resp[2] = math.floor(vehicle:get_mode() or 0)
    return send_can(C.TX_INIT_THRUSTERS, tx_arm_resp)
end

-- Transmit 3-byte health/telemetry frame on TX_HEALTH (41): [marker, armed (0/1), mode]
local function send_health_status(marker)
    tx_health_status[1] = marker
    tx_health_status[2] = arming:is_armed() and 1 or 0
    tx_health_status[3] = math.floor(vehicle:get_mode() or 0)
    return send_can(C.TX_HEALTH, tx_health_status)
end

-- Zero-allocation protected wrappers for ArduSub API calls
local function safe_set_mode(mode)
    return pcall(vehicle.set_mode, vehicle, mode)
end

local function safe_disarm()
    return pcall(arming.disarm, arming)
end

local function safe_arm()
    local ok, armed = pcall(arming.arm, arming)
    return ok and armed == true
end

-- Reset armed-session heartbeat & watchdog timers
local function reset_armed_timers(now)
    last_ctrl_ms = now
    last_heartbeat_tx_ms = now
    missed_heartbeats = 0
    heartbeat_awaiting = false
    auto_surface_active = false
    watchdog_tripped = false
    watchdog_warned = false
end

-- Override RC channel PWM (0 to release override)
local function set_override(channel, pwm)
    local ch = get_rc_channel(channel)
    if ch then
        ch:set_override(pwm)
    end
end

-- Neutralize all control channels to 1500 (stopped/center)
local function neutralize_controls()
    for i = 1, #control_channels do
        set_override(control_channels[i], 1500)
    end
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
    for i = 1, #control_channels do
        if i == 3 then
            set_override(control_channels[i], heave_pwm)
        else
            set_override(control_channels[i], 1500)
        end
    end
end

-- Record valid communication from topside PC and cancel auto-surface if active
local function on_topside_activity()
    last_rx_ms = now_ms()
    heartbeat_awaiting = false
    missed_heartbeats = 0
    if auto_surface_active then
        auto_surface_active = false
        neutralize_controls()
        gcs:send_text(6, "CAN failsafe: link restored, auto-surface cancelled")
    end
end

-- Release all RC overrides back to autopilot control
local function clear_control_overrides()
    for i = 1, #control_channels do
        set_override(control_channels[i], 0)
    end
end

-- Convert 0..255 byte value to 1100..1900 RC PWM (126..129 -> 1500 neutral), scaled by axis gain.
-- Global max_speed_percent is enforced across all flight modes by ArduSub's MOT_PWM_MIN / MOT_PWM_MAX.
local function byte_to_rc_pwm(value, axis_gain_pct)
    if max_speed_percent == 0 or not value or (value >= 126 and value <= 129) then
        return 1500
    end
    local clamped = math.max(0, math.min(255, value))
    local norm = (clamped / 127.5) - 1.0
    local scale = (axis_gain_pct or 100) / 100.0
    return math.floor(1500 + (norm * 400 * scale) + 0.5)
end

-- Convert 0..255 byte value to 1100..1900 motor PWM for direct output with deadzone,
-- scaled by max_speed_percent so bench tests respect the global speed limit.
local function byte_to_motor_pwm(value)
    if max_speed_percent == 0 or not value or (value >= 126 and value <= 129) then
        return 1500
    end
    local clamped = math.max(0, math.min(255, value))
    local raw_pwm = 1100 + (clamped * 800 / 255)
    local scaled = 1500 + ((raw_pwm - 1500) * (max_speed_percent / 100.0))
    return math.floor(scaled + 0.5)
end

-- Process incoming pilot controller inputs
local function handle_controller_values(data)
    init_rc_channels()
    for i = 1, C.CONTROL_DLC do
        set_override(control_channels[i], byte_to_rc_pwm(data[i], axis_gains[i]))
    end
    last_ctrl_ms = now_ms()
    watchdog_tripped = false
    watchdog_warned = false
end

-- Force all 6 direct motor channels back to 1500 neutral immediately
local function neutralize_motor_outputs()
    for channel = 0, 5 do
        pcall(SRV_Channels.set_output_pwm_chan_timeout, SRV_Channels, motor_channels[channel + 1], 1500, 50)
    end
end

-- Cancel an active bench motor test (used on emergency disarm or external disarm)
local function cancel_motor_test()
    if not motor_test_active then return end
    motor_test_active = false
    neutralize_motor_outputs()
end

-- Direct motor test completion
local function end_motor_test()
    motor_test_active = false
    last_ctrl_ms = now_ms()
    neutralize_motor_outputs()

    -- Safety restoration: Always restore the prior flight mode, and disarm if
    -- the vehicle was disarmed before the test.
    last_requested_mode = -1
    if not was_armed_before_test then
        safe_disarm()
        if not arming:is_armed() then
            clear_control_overrides()
            was_armed = false
        else
            neutralize_controls()
        end
        safe_set_mode(saved_mode_before_test)
    else
        safe_set_mode(saved_mode_before_test)
        neutralize_controls()
    end

    send_u8(C.TX_TEST_MOTOR, 1)
    gcs:send_text(6, "CAN bridge: motor test complete")
end

-- Apply direct motor test outputs (file-scoped to avoid closure allocation in pcall)
-- Applies MOT_1..6_DIRECTION so bench tests match flight spin direction
local function apply_motor_test_outputs(data, duration_ms)
    for channel = 0, 5 do
        local pwm = byte_to_motor_pwm(data[channel + 1])
        if pwm ~= 1500 and param and param.get then
            local dir = param:get("MOT_" .. tostring(channel + 1) .. "_DIRECTION")
            if dir and dir < 0 then
                pwm = 3000 - pwm
            end
        end
        SRV_Channels:set_output_pwm_chan_timeout(
            motor_channels[channel + 1],
            pwm,
            duration_ms + 50
        )
    end
end

-- Handle direct motor test command from GUI
local function handle_motor_test(data)
    on_topside_activity()
    if motor_test_active then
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

    refresh_motor_channels_from_params()
    was_armed_before_test = arming:is_armed()
    saved_mode_before_test = vehicle:get_mode() or 0

    -- Neutralize any active RC overrides before entering MANUAL mode (19) so
    -- stale stick inputs cannot drive thrusters during the bench test
    neutralize_controls()

    -- Always switch to MANUAL mode (19) during bench motor tests so IMU attitude controller
    -- does not fight the test or drive other thrusters
    safe_set_mode(19)
    if vehicle:get_mode() ~= 19 then
        if not was_armed_before_test then
            clear_control_overrides()
        end
        safe_set_mode(saved_mode_before_test)
        gcs:send_text(3, "CAN bridge: motor test failed to enter MANUAL mode")
        send_u8(C.TX_TEST_MOTOR, 0)
        return
    end
    if not was_armed_before_test then
        safe_arm()
    end

    if not arming:is_armed() then
        if not was_armed_before_test then
            clear_control_overrides()
        end
        safe_set_mode(saved_mode_before_test)
        gcs:send_text(3, "CAN bridge: motor test arm failed")
        send_u8(C.TX_TEST_MOTOR, 0)
        return
    end

    local ok = pcall(apply_motor_test_outputs, data, duration_ms)
    if ok then
        motor_test_active = true
        motor_test_start_ms = now_ms()
        motor_test_dur_ms = duration_ms
    else
        neutralize_motor_outputs()
        if not was_armed_before_test then
            safe_disarm()
            if not arming:is_armed() then
                clear_control_overrides()
            end
        end
        safe_set_mode(saved_mode_before_test)
        gcs:send_text(3, "CAN bridge: motor test output failed")
        send_u8(C.TX_TEST_MOTOR, 0)
    end
end

-- ==============================================================================
-- Unified Generic ArduSub Parameter Protocol (CAN ID 120 -> 121)
-- ==============================================================================
-- Chunked TX (GUI -> Pixhawk, ID 120):
--   Header byte 1: (seq << 4) | ftype, where seq in 0..15, ftype in 0..3
--   ftype 0: Name chunk 0 (chars  1..7,  up to 7 ASCII bytes)
--   ftype 1: Name chunk 1 (chars  8..14, up to 7 ASCII bytes)
--   ftype 2: Name chunk 2 (chars 15..16, up to 2 ASCII bytes)
--   ftype 3: Execute
--     GET (2 B): [hdr, name_len]
--     SET (7 B): [hdr, name_len, save_flag (0=RAM, 1=Flash), float32_le (4 B)]
--
-- Reply (Pixhawk -> GUI, ID 121, always 6 B):
--   [seq, status, float32_le (4 B)]
--   status: 1=OK, 0=NOT_FOUND, 2=INVALID_VALUE, 3=WRITE_FAILED,
--           4=DISARM_REQUIRED, 5=INCOMPLETE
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
    elseif name:match("^SERVO[1-6]_FUNCTION$") then
        refresh_motor_channels_from_params()
    elseif name:match("^RCMAP_") then
        rc_channels_initialized = false
        init_rc_channels()
    end
end

function param_io.handle(data, dlc)
    on_topside_activity()
    if dlc < 1 then
        param_io.send_reply(0, C.PARAM_INVALID_VALUE, 0.0)
        return
    end

    local hdr   = math.floor(data[1] or 0)
    local seq   = math.floor(hdr / 16) % 16
    local ftype = hdr % 16

    -- Name chunks (ftype 0, 1, 2)
    if ftype == 0 then
        local count = math.min(7, dlc - 1)
        param_io.seq = seq
        param_io.name_len = count
        for i = 1, count do
            param_io.name_buf[i] = data[i + 1]
        end
        return
    elseif ftype == 1 then
        if param_io.seq == seq and param_io.name_len == 7 then
            local count = math.min(7, dlc - 1)
            for i = 1, count do
                param_io.name_buf[7 + i] = data[i + 1]
            end
            param_io.name_len = 7 + count
        else
            param_io.seq = -1
        end
        return
    elseif ftype == 2 then
        if param_io.seq == seq and param_io.name_len == 14 then
            local count = math.min(C.PARAM_MAX_NAME_LEN - 14, dlc - 1)
            for i = 1, count do
                param_io.name_buf[14 + i] = data[i + 1]
            end
            param_io.name_len = 14 + count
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
    if arming:is_armed() and (
        name:match("^MOT_%d+_DIRECTION$") or
        name:match("^SERVO%d+_FUNCTION$") or
        name:match("^SERVO%d+_REVERSED$") or
        name:match("^RCMAP_") or
        name == "FRAME_CONFIG" or
        name == "AHRS_ORIENTATION" or
        name:match("^CUST_ROT")
    ) then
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
    if updated == nil then
        updated = val
    end
    param_io.send_reply(seq, C.PARAM_OK, updated)
end

-- ==============================================================================
-- AHRS IMU Telemetry Streaming (Attitude, Gyro, Accel)
-- ==============================================================================
-- Pack signed 16-bit little-endian integer into static buffer (zero heap alloc)
function imu.write_i16_le(buf, idx, val)
    if type(val) ~= "number" or val ~= val then
        val = 0
    end
    local v = math.floor(val + (val >= 0 and 0.5 or -0.5))
    if v > 32767 then v = 32767 elseif v < -32768 then v = -32768 end
    if v < 0 then v = v + 65536 end
    buf[idx]     = v % 256
    buf[idx + 1] = math.floor(v / 256)
end

function imu.read_angle_deg(rad_fn, legacy_fn)
    local fn = rad_fn or legacy_fn
    if not fn then return 0 end
    local ok, v = pcall(fn, ahrs)
    if not ok or type(v) ~= "number" or v ~= v then return 0 end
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
        -- Wrap yaw into [-180, 180] so deg*100 never clamps int16 even if AHRS reports [0, 360)
        while yaw_deg > 180.0 do yaw_deg = yaw_deg - 360.0 end
        while yaw_deg < -180.0 do yaw_deg = yaw_deg + 360.0 end
        local ok_h, healthy = false, false
        if ahrs.healthy then
            ok_h, healthy = pcall(ahrs.healthy, ahrs)
        end
        imu.write_i16_le(imu.buf_att, 1, roll_deg * 100.0)
        imu.write_i16_le(imu.buf_att, 3, pitch_deg * 100.0)
        imu.write_i16_le(imu.buf_att, 5, yaw_deg * 100.0)
        imu.buf_att[7] = (ok_h and healthy) and 1 or 0
        send_can(C.TX_IMU_ATT, imu.buf_att)
    end

    -- Gyroscope (ID 183): [gx_i16, gy_i16, gz_i16] (deg/s * 100)
    if (math.floor(mask / 2) % 2) == 1 and ahrs.get_gyro then
        local ok_g, g = pcall(ahrs.get_gyro, ahrs)
        if ok_g and g then
            imu.write_i16_le(imu.buf_gyro, 1, g:x() * C.RAD_TO_DEG * 100.0)
            imu.write_i16_le(imu.buf_gyro, 3, g:y() * C.RAD_TO_DEG * 100.0)
            imu.write_i16_le(imu.buf_gyro, 5, g:z() * C.RAD_TO_DEG * 100.0)
            send_can(C.TX_IMU_GYRO, imu.buf_gyro)
        end
    end

    -- Accelerometer (ID 184): [ax_i16, ay_i16, az_i16] (m/s^2 * 100)
    if (math.floor(mask / 4) % 2) == 1 and ahrs.get_accel then
        local ok_a, a = pcall(ahrs.get_accel, ahrs)
        if ok_a and a then
            imu.write_i16_le(imu.buf_accel, 1, a:x() * 100.0)
            imu.write_i16_le(imu.buf_accel, 3, a:y() * 100.0)
            imu.write_i16_le(imu.buf_accel, 5, a:z() * 100.0)
            send_can(C.TX_IMU_ACCEL, imu.buf_accel)
        end
    end
end

-- Get/Set AHRS IMU telemetry stream config (ID 180 -> 181)
-- Empty (0 B) = Get; [rate_hz (0..25), mask (0..7)] = Set
function imu.handle_config(data, dlc)
    on_topside_activity()
    if dlc >= 1 then
        local rate = math.max(0, math.min(C.IMU_MAX_RATE_HZ, math.floor(data[1] or 0)))
        imu.rate_hz = rate
        imu.interval_ms = (rate > 0) and math.floor(1000 / rate) or 0
        if dlc >= 2 then
            imu.mask = math.floor(data[2] or C.IMU_MASK_ALL) % 8
        end
        -- Trigger immediate first sample on next periodic check when enabled
        if imu.interval_ms > 0 then
            local now = now_ms()
            imu.last_tx_ms = (now >= imu.interval_ms) and (now - imu.interval_ms) or 0
        end
    end
    imu.buf_cfg[1] = imu.rate_hz
    imu.buf_cfg[2] = imu.mask
    send_can(C.TX_IMU_CONFIG, imu.buf_cfg)
end

-- ==============================================================================
-- Frame Dispatcher
-- ==============================================================================
local function handle_frame(frame, dev)
    -- Filter out extended 29-bit frames (DroneCAN traffic), error frames, and RTRs
    if frame:isExtended() or frame:isErrorFrame() or frame:isRemoteTransmissionRequest() then
        return
    end

    local rx_id = frame:id_signed()
    if rx_id < 0 or rx_id > 0x7FF or not BRIDGE_RX_IDS[rx_id] then
        return
    end

    active_can_dev = dev -- remember which port is actively communicating with the GUI

    local dlc = frame:dlc()
    if dlc > 8 then dlc = 8 end
    for i = 0, dlc - 1 do
        rx_data[i + 1] = frame:data(i)
    end

    -- 1. Health Ping / Heartbeat ACK / Connection Check
    if rx_id == C.RX_HEALTH then
        on_topside_activity()
        -- Only reply with TX_HEALTH (41) if this is a GUI-initiated probe (empty or payload ~= 2).
        -- Payload [2] is the GUI's ACK to a Pixhawk-initiated heartbeat ping and must not echo back.
        if dlc == 0 or rx_data[1] ~= C.HEALTH_ROV_PING then
            send_health_status(C.HEALTH_GUI_PROBE)
        end

    -- 2. Init Connection to Frontend
    elseif rx_id == C.RX_INIT_CONN then
        on_topside_activity()
        send_u8(C.TX_INIT_CONN, 1)

    -- 3. Arm Thrusters / Init Motors
    elseif rx_id == C.RX_INIT_THRUSTERS then
        on_topside_activity()
        if motor_test_active then
            gcs:send_text(4, "CAN bridge: cannot arm while motor test active")
            send_arm_resp(false)
            return
        end
        neutralize_controls()
        last_requested_mode = -1
        if dlc >= 1 then
            local req_mode = rx_data[1]
            if req_mode == 0 or req_mode == 2 or req_mode == 19 then
                safe_set_mode(req_mode)
            end
        else
            -- Legacy empty-payload arm defaults to STABILIZE (0) if currently MANUAL
            local mode = vehicle:get_mode()
            if not mode or mode == 19 then
                safe_set_mode(0)
            end
        end
        safe_arm()

        local armed = arming:is_armed()
        if armed then
            reset_armed_timers(now_ms())
            was_armed = true
            gcs:send_text(6, "CAN bridge: armed in mode " .. tostring(vehicle:get_mode()))
        else
            clear_control_overrides()
            gcs:send_text(3, "CAN bridge: arming rejected (check ARMING_SKIPCHK & safety)")
        end
        send_arm_resp(armed)

    -- 4. Disarm Thrusters
    elseif rx_id == C.RX_DEINIT_THRUST then
        on_topside_activity()
        cancel_motor_test()
        neutralize_controls()
        safe_disarm()
        local disarmed = not arming:is_armed()
        if disarmed then
            clear_control_overrides()
            was_armed = false
        else
            neutralize_controls()
        end
        watchdog_tripped = true
        send_u8(C.TX_DEINIT_THRUST, disarmed and 1 or 0)
        gcs:send_text(disarmed and 6 or 3, disarmed and "CAN bridge: disarmed" or "CAN bridge: disarm failed")

    -- 5. Reset Error
    elseif rx_id == C.RX_RESET_ERR then
        on_topside_activity()
        watchdog_tripped = false
        watchdog_warned = false
        last_ctrl_ms = now_ms()
        send_u8(C.TX_RESET_ERR, 1)

    -- 6. Driving / Controller Values (Manual, Stabilize, or Depth Hold)
    elseif rx_id == C.RX_CTRL_STABILIZE or rx_id == C.RX_CTRL_DEPTH_HOLD or rx_id == C.RX_CTRL_MANUAL then
        on_topside_activity()
        if not motor_test_active and dlc >= C.CONTROL_DLC then
            -- Flight mode selection from GUI:
            -- RX_CTRL_MANUAL     (90) switches to MANUAL (direct open-loop, mode 19)
            -- RX_CTRL_STABILIZE  (100) switches to STABILIZE (attitude hold, mode 0)
            -- RX_CTRL_DEPTH_HOLD (110) switches to ALT_HOLD (depth + attitude hold, mode 2)
            local target_mode = 0
            if rx_id == C.RX_CTRL_DEPTH_HOLD then
                target_mode = 2
            elseif rx_id == C.RX_CTRL_MANUAL then
                target_mode = 19
            end

            if target_mode ~= vehicle:get_mode() then
                if target_mode ~= last_requested_mode or elapsed_ms(last_mode_change_ms) >= C.MODE_RETRY_INTERVAL_MS then
                    last_requested_mode = target_mode
                    last_mode_change_ms = now_ms()
                    safe_set_mode(target_mode)
                end
            else
                last_requested_mode = target_mode
            end

            if arming:is_armed() then
                handle_controller_values(rx_data)
            end
        end

    -- 7. Unified Generic ArduSub Parameter Get/Set (ID 120 -> 121)
    elseif rx_id == C.RX_PARAM then
        param_io.handle(rx_data, dlc)

    -- 8. Direct Motor Test (Bench Thruster Test)
    elseif rx_id == C.RX_TEST_MOTOR then
        on_topside_activity()
        if dlc == C.MOTOR_TEST_DLC then
            handle_motor_test(rx_data)
        else
            gcs:send_text(3, "CAN bridge: motor test payload must be 7 bytes")
            send_u8(C.TX_TEST_MOTOR, 0)
        end

    -- 9. Update Cycle Time
    elseif rx_id == C.RX_UPDATE_CYCLE then
        on_topside_activity()
        if dlc >= 1 then
            local candidate = (dlc >= 2) and rx_data[2] or rx_data[1]
            if candidate and candidate >= C.MIN_CYCLE_TIME_MS and candidate <= C.MAX_CYCLE_TIME_MS then
                cycle_time_ms = candidate
            end
        end
        send_u8(C.TX_UPDATE_CYCLE, cycle_time_ms)

    -- 10. Get/Set AHRS IMU Telemetry Stream Config (ID 180 -> 181)
    elseif rx_id == C.RX_IMU_CONFIG then
        imu.handle_config(rx_data, dlc)
    end
end

-- File-scoped CAN drainage helper (avoids allocating function closures in fast tick loop)
local function drain_device(dev)
    if not dev then return end
    local count = 0
    while count < C.MAX_FRAMES_PER_DEVICE do
        local frame = dev:read_frame()
        if not frame then
            break
        end
        count = count + 1
        local ok, err = pcall(handle_frame, frame, dev)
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
            return 1000 -- Retry every 1000ms until a CAN driver is ready
        end
        init_motor_channels()
        refresh_motor_channels_from_params()
        init_rc_channels()
        init_axis_gains()
        init_speed_limit()
        local ports_str = (can_dev1 and "CAN1 " or "") .. (can_dev2 and "CAN2" or "")
        gcs:send_text(6, "CAN bridge: driver ready on " .. ports_str .. " (buffer " .. tostring(C.CAN_BUFFER_SIZE) .. ")")
    end

    -- Check if active direct motor test has completed
    if motor_test_active and elapsed_ms(motor_test_start_ms) >= motor_test_dur_ms then
        end_motor_test()
    end

    -- Process pending incoming CAN frames from both drivers up to device limit
    drain_device(can_dev1)
    drain_device(can_dev2)

    -- Periodic AHRS IMU Telemetry Stream (Attitude, Gyro, Accel)
    -- Only active when enabled by topside via RX_IMU_CONFIG (180), paused during bench motor tests,
    -- auto-surface failsafe, or if topside has been silent beyond IMU_IDLE_TIMEOUT_MS
    if imu.interval_ms > 0 and imu.mask > 0 and active_can_dev and not motor_test_active and not auto_surface_active then
        if elapsed_ms(last_rx_ms) < C.IMU_IDLE_TIMEOUT_MS and elapsed_ms(imu.last_tx_ms) >= imu.interval_ms then
            imu.last_tx_ms = now_ms()
            imu.send_telemetry()
        end
    end

    -- Safety Watchdog, Periodic Topside Heartbeat & Auto-Surface Failsafe
    -- (Suppressed during direct motor tests to prevent override conflicts)
    local is_armed = arming:is_armed()
    if is_armed then
        if not was_armed then
            was_armed = true
            reset_armed_timers(now_ms())
        end
        if not motor_test_active then
            -- 1. Pilot Input Watchdog (500ms): Neutralize controls on stick stream stop
            if not watchdog_tripped and elapsed_ms(last_ctrl_ms) > C.WATCHDOG_TIMEOUT_MS then
                watchdog_tripped = true
                if not watchdog_warned then
                    watchdog_warned = true
                    gcs:send_text(4, "CAN watchdog: pilot timeout, controls neutralized")
                end
            end

            -- 2. Periodic Topside Heartbeat Ping (every 2000ms) & Missed-Ping Counter
            if elapsed_ms(last_heartbeat_tx_ms) >= C.HEARTBEAT_INTERVAL_MS then
                if heartbeat_awaiting then
                    missed_heartbeats = missed_heartbeats + 1
                    if missed_heartbeats >= C.MAX_MISSED_HEARTBEATS and not auto_surface_active then
                        auto_surface_active = true
                        auto_surface_start_ms = now_ms()
                        last_requested_mode = -1
                        last_mode_change_ms = now_ms()
                        safe_set_mode(0) -- STABILIZE to keep level while surfacing
                        gcs:send_text(4, "CAN failsafe: link lost (" .. tostring(missed_heartbeats) .. " missed pings), auto-surfacing")
                    end
                end
                send_health_status(C.HEALTH_ROV_PING)
                heartbeat_awaiting = true
                last_heartbeat_tx_ms = now_ms()
            end

            -- 3. Apply Failsafe Output (Auto-Surface or Neutral Hold)
            if auto_surface_active then
                if elapsed_ms(auto_surface_start_ms) >= C.MAX_SURFACE_DURATION_MS then
                    auto_surface_active = false
                    missed_heartbeats = 0
                    heartbeat_awaiting = false
                    neutralize_controls()
                    safe_disarm()
                    if not arming:is_armed() then
                        clear_control_overrides()
                        was_armed = false
                    else
                        neutralize_controls()
                    end
                    watchdog_tripped = true
                    gcs:send_text(4, "CAN failsafe: auto-surface max duration reached, disarmed")
                else
                    if vehicle:get_mode() ~= 0 and elapsed_ms(last_mode_change_ms) >= C.MODE_RETRY_INTERVAL_MS then
                        last_mode_change_ms = now_ms()
                        safe_set_mode(0)
                    end
                    apply_surface_controls()
                end
            elseif watchdog_tripped then
                neutralize_controls()
            end
        end
    else
        -- If disarmed externally (e.g. from GCS or failsafe), cancel any motor test and clear overrides
        if was_armed or motor_test_active then
            cancel_motor_test()
            clear_control_overrides()
            was_armed = false
            watchdog_tripped = true
            watchdog_warned = false
            auto_surface_active = false
            missed_heartbeats = 0
            heartbeat_awaiting = false
        end
    end

    return cycle_time_ms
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
-- Return update() immediately so the script starts without an initial 1000ms dead delay
return update()
