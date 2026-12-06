-- test_can_bridge.lua
-- Standalone Pure-Lua Test Runner for can_bridge.lua
-- Target: Pixhawk 4 / ArduSub 4.7.2+
-- Usage: lua test_can_bridge.lua (or inside ArduPilot SITL)
-- Project: UStall ROV 2026

local script_dir = "./"
local info = debug.getinfo(1, "S")
if info and info.source and info.source:sub(1,1) == "@" then
    script_dir = info.source:sub(2):match("(.*[/\\])") or "./"
end
local mock = dofile(script_dir .. "mock_ardupilot.lua")

local passed = 0
local failed = 0

local function run_case(name, fn)
    io.write(string.format("  [TEST] %-55s ... ", name))
    mock.reset_state()
    dofile(script_dir .. "../can_bridge.lua")
    update() -- run initial tick for lazy init
    CAN.dev1.tx_queue = {}
    CAN.dev2.tx_queue = {}

    local ok, err = pcall(fn)
    if ok then
        print("\27[32mPASS\27[0m")
        passed = passed + 1
    else
        print("\27[31mFAIL\27[0m\n         Error: " .. tostring(err))
        failed = failed + 1
    end
end

local function assert_eq(actual, expected, msg)
    if actual ~= expected then
        error(string.format("%s (Expected: %s, Actual: %s)", msg or "Assertion failed", tostring(expected), tostring(actual)), 2)
    end
end

local function assert_true(cond, msg)
    if not cond then
        error(msg or "Assertion failed", 2)
    end
end

print(string.rep("=", 72))
print("  UStall ROV 2026 - ArduSub CAN Bridge Pure Lua Verification Suite")
print(string.rep("=", 72))

run_case("Health Ping (ID 40 -> 41 [1, armed, mode])", function()
    CAN.dev1:push_rx(40, {})
    local _, delay = update()
    assert_eq(delay, 10, "Cycle delay")
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f ~= nil, "Response must exist")
    assert_eq(f:id_signed(), 41, "Response ID")
    assert_eq(f:dlc(), 3, "DLC")
    assert_eq(f:data(0), 1, "Marker")
    assert_eq(f:data(1), 0, "Armed state (disarmed)")
    assert_eq(f:data(2), vehicle:get_mode(), "Flight mode")
end)

run_case("Init Connection (ID 50 -> 51 [1])", function()
    CAN.dev1:push_rx(50, {})
    update()
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f ~= nil)
    assert_eq(f:id_signed(), 51)
    assert_eq(f:data(0), 1)
end)

run_case("Init Thrusters Arming (ID 60 -> 61, Mode 0)", function()
    CAN.dev1:push_rx(60, {})
    update()
    assert_true(arming:is_armed(), "Vehicle should be armed")
    assert_eq(vehicle:get_mode(), 0, "Mode should be 0 (STABILIZE)")
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_eq(f:id_signed(), 61)
    assert_eq(f:dlc(), 2)
    assert_eq(f:data(0), 1)
    assert_eq(f:data(1), 0)
end)

run_case("Pilot Drive Static Throttle (ID 100 -> RC Overrides)", function()
    CAN.dev1:push_rx(60, {})
    update()
    CAN.dev1.tx_queue = {}

    -- Forward=255, Lateral=0, Throttle=127, Yaw=191, Pitch=127, Roll=127
    CAN.dev1:push_rx(100, {255, 0, 127, 191, 127, 127})
    update()

    assert_eq(vehicle:get_mode(), 0, "Flight mode")
    assert_eq(rc:get_channel(5).override_pwm, 1900, "RC5 Forward")
    assert_eq(rc:get_channel(6).override_pwm, 1100, "RC6 Lateral")
    assert_eq(rc:get_channel(3).override_pwm, 1500, "RC3 Throttle")
    assert_true(math.abs(rc:get_channel(4).override_pwm - 1700) <= 2, "RC4 Yaw")
end)

run_case("Pilot Drive Dynamic Throttle (ID 110 -> Mode 2 ALT_HOLD)", function()
    CAN.dev1:push_rx(60, {})
    update()
    CAN.dev1.tx_queue = {}

    CAN.dev1:push_rx(110, {127, 127, 255, 127, 127, 127})
    update()

    assert_eq(vehicle:get_mode(), 2, "Flight mode must switch to ALT_HOLD")
    assert_eq(rc:get_channel(3).override_pwm, 1900, "RC3 Throttle Heave")
end)

run_case("Pilot Drive Manual Mode (ID 90 -> Mode 19 MANUAL)", function()
    CAN.dev1:push_rx(60, {})
    update()
    CAN.dev1.tx_queue = {}

    CAN.dev1:push_rx(90, {255, 127, 127, 127, 127, 127})
    update()

    assert_eq(vehicle:get_mode(), 19, "Flight mode must switch to MANUAL")
    assert_eq(rc:get_channel(5).override_pwm, 1900, "RC5 Forward")
end)

run_case("Watchdog Timeout Neutralizes Controls (500ms)", function()
    CAN.dev1:push_rx(60, {})
    update()
    CAN.dev1:push_rx(100, {255, 127, 127, 127, 127, 127})
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1900)

    mock.advance_time(600)
    update()

    for ch = 1, 6 do
        assert_eq(rc:get_channel(ch).override_pwm, 1500, "RC" .. ch .. " must neutralize")
    end
end)

run_case("Auto-Surface on 2 Missed Health Pings & Recovery (ID 41/40 [2])", function()
    CAN.dev1:push_rx(60, {})
    update()
    CAN.dev1:push_rx(90, {255, 127, 127, 127, 127, 127})
    update()
    assert_eq(vehicle:get_mode(), 19)
    CAN.dev1.tx_queue = {}

    -- Ping #1 at 2000ms (ID 41, payload [2])
    mock.advance_time(2000)
    update()
    local p1 = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(p1 ~= nil and p1:id_signed() == 41 and p1:data(0) == 2, "Ping #1 sent on ID 41 [2]")

    -- Ping #2 at 4000ms (1 missed)
    mock.advance_time(2000)
    update()
    local p2 = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(p2 ~= nil and p2:id_signed() == 41 and p2:data(0) == 2, "Ping #2 sent on ID 41 [2]")
    assert_eq(rc:get_channel(3).override_pwm, 1500, "Still neutral after 1 missed ping")

    -- At 6000ms (2 missed) -> Auto-Surface in STABILIZE (0) at 1550 us
    mock.advance_time(2000)
    update()
    assert_eq(vehicle:get_mode(), 0, "Switched to STABILIZE")
    assert_eq(rc:get_channel(3).override_pwm, 1550, "RC3 gentle upward thrust 1550 us")

    -- Topside replies ID 40 [2] -> cancels auto-surface without echoing ID 41
    CAN.dev1.tx_queue = {}
    CAN.dev1:push_rx(40, {2})
    update()
    assert_eq(rc:get_channel(3).override_pwm, 1500, "Returned to neutral on link recovery")
    assert_eq(#CAN.dev1.tx_queue, 0, "No echo on ID 40 [2]")
end)

run_case("Deinit Thrusters Disarms & Releases RC Overrides (ID 70)", function()
    CAN.dev1:push_rx(60, {})
    update()
    CAN.dev1.tx_queue = {}

    CAN.dev1:push_rx(70, {})
    update()

    assert_eq(arming:is_armed(), false, "Must be disarmed")
    for ch = 1, 6 do
        assert_eq(rc:get_channel(ch).override_pwm, 0, "RC" .. ch .. " must release override (0)")
    end
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_eq(f:id_signed(), 71)
    assert_eq(f:data(0), 1)
end)

run_case("Direct Motor Test Execution & Safety Restore (ID 170)", function()
    assert_eq(arming:is_armed(), false)
    -- Motor 1: 145 (1560 us), Duration 50 (500 ms)
    CAN.dev1:push_rx(170, {145, 128, 128, 128, 128, 128, 50})
    update()

    assert_eq(arming:is_armed(), true, "Must temporarily arm")
    assert_eq(vehicle:get_mode(), 19, "Must switch to MANUAL mode 19")
    assert_true(math.abs(SRV_Channels.outputs[0].pwm - 1560) <= 5, "M1 PWM")

    -- Advance time past duration (550ms)
    mock.advance_time(550)
    update()

    assert_eq(SRV_Channels.outputs[0].pwm, 1500, "M1 restored to 1500")
    assert_eq(arming:is_armed(), false, "Vehicle restored to disarmed")
    assert_eq(vehicle:get_mode(), 0, "Prior flight mode (STABILIZE) restored")
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f ~= nil)
    assert_eq(f:id_signed(), 171)
    assert_eq(f:data(0), 1)
end)

run_case("Dual CAN Port Redundancy (CAN1 <-> CAN2)", function()
    CAN.dev2:push_rx(40, {})
    update()
    local f2 = table.remove(CAN.dev2.tx_queue, 1)
    assert_true(f2 ~= nil, "Reply on CAN2")
    assert_eq(f2:id_signed(), 41)
    assert_eq(#CAN.dev1.tx_queue, 0, "CAN1 unaffected")
end)

run_case("DroneCAN Extended 29-bit & Error Frame Filtering", function()
    CAN.dev1:push_rx(0x1F001234, {1,2,3,4}, true, false, false) -- ext
    CAN.dev1:push_rx(40, {}, false, true, false) -- err
    CAN.dev1:push_rx(40, {}, false, false, true) -- rtr
    update()
    assert_eq(#CAN.dev1.tx_queue, 0, "All filtered out")
end)

local function param_get(name, seq)
    seq = (seq or 0) % 16
    local len = #name
    local idx = 0
    for offset = 1, len, 7 do
        local payload = { (seq * 16) + idx }
        for i = offset, math.min(offset + 6, len) do
            payload[#payload + 1] = string.byte(name, i)
        end
        CAN.dev1:push_rx(120, payload)
        idx = idx + 1
    end
    CAN.dev1:push_rx(120, { (seq * 16) + 3, len })
    update()
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f ~= nil and f:id_signed() == 121 and f:dlc() == 6, "Expected 6-byte TX_PARAM (121)")
    local v = string.unpack("<f", string.char(f:data(2), f:data(3), f:data(4), f:data(5)))
    return f:data(0), f:data(1), v
end

local function param_set(name, val, save, seq)
    seq = (seq or 0) % 16
    local len = #name
    local idx = 0
    for offset = 1, len, 7 do
        local payload = { (seq * 16) + idx }
        for i = offset, math.min(offset + 6, len) do
            payload[#payload + 1] = string.byte(name, i)
        end
        CAN.dev1:push_rx(120, payload)
        idx = idx + 1
    end
    local b = string.pack("<f", val)
    local b1, b2, b3, b4 = string.byte(b, 1, 4)
    CAN.dev1:push_rx(120, { (seq * 16) + 3, len, (save == 0) and 0 or 1, b1, b2, b3, b4 })
    update()
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f ~= nil and f:id_signed() == 121 and f:dlc() == 6, "Expected 6-byte TX_PARAM (121)")
    local v = string.unpack("<f", string.char(f:data(2), f:data(3), f:data(4), f:data(5)))
    return f:data(0), f:data(1), v
end

run_case("Arm in Requested Mode & Global Speed Limit (ID 60 [19], Unified Param 120)", function()
    local _, st1, v1 = param_set("MOT_PWM_MIN", 1300, 1, 1)
    local _, st2, v2 = param_set("MOT_PWM_MAX", 1700, 1, 2)
    assert_eq(st1, 1, "MOT_PWM_MIN OK")
    assert_eq(st2, 1, "MOT_PWM_MAX OK")
    assert_eq(math.floor(v1 + 0.5), 1300, "MOT_PWM_MIN saved to 1300")
    assert_eq(math.floor(v2 + 0.5), 1700, "MOT_PWM_MAX saved to 1700")

    -- Bench motor test (ID 170) is scaled by 50% (1900 -> 1700)
    CAN.dev1:push_rx(170, {255, 128, 128, 128, 128, 128, 50})
    update()
    assert_eq(SRV_Channels.outputs[0].pwm, 1700, "Bench motor test scaled to 50% (1700 us)")
    mock.advance_time(550)
    update()
    CAN.dev1.tx_queue = {}

    CAN.dev1:push_rx(60, {19})
    update()
    assert_eq(arming:is_armed(), true)
    assert_eq(vehicle:get_mode(), 19, "Armed in MANUAL")
    CAN.dev1.tx_queue = {}

    -- RC override is NOT double-scaled (MOT_PWM_MIN/MAX scales all ArduSub motor outputs globally)
    CAN.dev1:push_rx(90, {255, 0, 127, 127, 127, 127})
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1900, "RC5 full range (global cap via MOT_PWM_MAX)")
    assert_eq(rc:get_channel(6).override_pwm, 1100, "RC6 full range (global cap via MOT_PWM_MIN)")

    -- 0% speed limit saves valid MOT_PWM_MIN=1499 / MOT_PWM_MAX=1501 and neutralizes RC
    param_set("MOT_PWM_MIN", 1499, 1, 3)
    param_set("MOT_PWM_MAX", 1501, 1, 4)
    CAN.dev1:push_rx(90, {255, 0, 127, 127, 127, 127})
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1500, "RC5 at 0% is neutral 1500")

    -- Restore speed limit to 100% for subsequent tests (shared Lua state)
    param_set("MOT_PWM_MIN", 1100, 1, 5)
    param_set("MOT_PWM_MAX", 1900, 1, 6)
end)

run_case("Emergency Disarm Cancels Active Motor Test (ID 70)", function()
    CAN.dev1:push_rx(170, {145, 128, 128, 128, 128, 128, 100})
    update()
    assert_eq(arming:is_armed(), true)
    CAN.dev1.tx_queue = {}

    mock.advance_time(200)
    CAN.dev1:push_rx(70, {})
    update()
    assert_eq(arming:is_armed(), false, "Must disarm immediately")
    assert_eq(SRV_Channels.outputs[0].pwm, 1500, "Motor 1 neutralized")
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f ~= nil and f:id_signed() == 71 and f:data(0) == 1)

    mock.advance_time(1000)
    update()
    assert_eq(#CAN.dev1.tx_queue, 0, "No stale ID 171 after cancelled test")
end)

run_case("Empty Cycle Time Frame Ignores Stale Buffer (ID 160)", function()
    CAN.dev1:push_rx(40, {50})
    update()
    CAN.dev1.tx_queue = {}

    CAN.dev1:push_rx(160, {})
    local _, delay = update()
    assert_eq(delay, 10, "Must keep 10 ms cycle time")
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f ~= nil and f:id_signed() == 161 and f:data(0) == 10)
end)

run_case("Motor Config Directions & ESC Port Mapping (Unified Param 120 -> 121)", function()
    local _, st1 = param_set("MOT_1_DIRECTION", -1, 1, 1)
    local _, st2 = param_set("SERVO2_FUNCTION", 33, 1, 2)
    local _, st3 = param_set("SERVO1_FUNCTION", 34, 1, 3)
    assert_eq(st1, 1)
    assert_eq(st2, 1)
    assert_eq(st3, 1)
    assert_eq(param:get("MOT_1_DIRECTION"), -1)
    assert_eq(param:get("SERVO2_FUNCTION"), 33)

    -- Writes while armed must return DISARM_REQUIRED (4)
    CAN.dev1:push_rx(60, {0})
    update()
    CAN.dev1.tx_queue = {}
    local _, st_arm, v_arm = param_set("MOT_1_DIRECTION", 1, 1, 4)
    assert_eq(st_arm, 4, "MOT_1_DIRECTION rejected while armed")
    assert_eq(math.floor(v_arm), -1, "MOT_1_DIRECTION unchanged while armed")
end)

run_case("Per-Axis Gains Scaling & Persistence (Unified Param 120 -> 121)", function()
    local gains = {50, 25, 100, 50, 0, 100}
    for i = 1, 6 do
        local _, st = param_set("SCR_USER" .. tostring(i), gains[i] + 1, 1, i)
        assert_eq(st, 1)
    end
    assert_eq(param:get("SCR_USER1"), 51, "SCR_USER1 saved as gain+1")
    assert_eq(param:get("SCR_USER5"), 1, "SCR_USER5 saved 0% as 1")

    CAN.dev1:push_rx(60, {0})
    update()
    CAN.dev1:push_rx(100, {255, 255, 255, 127, 255, 127})
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1700, "RC5 Forward 50%")
    assert_eq(rc:get_channel(6).override_pwm, 1600, "RC6 Lateral 25%")
    assert_eq(rc:get_channel(2).override_pwm, 1500, "RC2 Pitch 0%")
end)

run_case("Non-Bridge Traffic on CAN2 Does Not Hijack Active Port", function()
    CAN.dev1:push_rx(60, {0})
    update()
    CAN.dev1.tx_queue = {}
    CAN.dev2.tx_queue = {}

    -- Push Gripper (0x301) and DroneCAN extended frame on CAN2
    CAN.dev2:push_rx(0x301, {0, 45, 0})
    CAN.dev2:push_rx(0x18000001, {1, 2, 3}, true, false, false)
    update()

    mock.advance_time(2000)
    update()
    local hb1 = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(hb1 ~= nil and hb1:id_signed() == 41 and hb1:data(0) == 2, "Heartbeat stays on CAN1")
    assert_eq(#CAN.dev2.tx_queue, 0, "CAN2 must not receive replies")
end)

run_case("Rapid Flight Mode Switching & Arm Guard During Motor Test", function()
    CAN.dev1:push_rx(60, {19})
    update()
    assert_eq(vehicle:get_mode(), 19)

    mock.advance_time(50)
    CAN.dev1:push_rx(100, {127, 127, 127, 127, 127, 127})
    update()
    assert_eq(vehicle:get_mode(), 0, "Immediate switch to STABILIZE")

    mock.advance_time(50)
    CAN.dev1:push_rx(110, {127, 127, 127, 127, 127, 127})
    update()
    assert_eq(vehicle:get_mode(), 2, "Immediate switch to ALT_HOLD")

    -- Disarm, start motor test, verify ID 60 is rejected mid-test
    CAN.dev1:push_rx(70, {})
    update()
    CAN.dev1:push_rx(170, {160, 128, 128, 128, 128, 128, 50})
    update()
    CAN.dev1.tx_queue = {}

    mock.advance_time(100)
    CAN.dev1:push_rx(60, {0})
    update()
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f ~= nil and f:id_signed() == 61 and f:data(0) == 0, "Arm rejected mid-test")
    assert_eq(vehicle:get_mode(), 19, "Stays in MANUAL during motor test")
end)

run_case("Unified Generic Parameter Protocol & Validation (ID 120 -> 121)", function()
    -- GET ATC_RAT_RLL_P (default 0.135)
    local seq, st, v = param_get("ATC_RAT_RLL_P", 1)
    assert_eq(seq, 1)
    assert_eq(st, 1, "GET OK")
    assert_true(math.abs(v - 0.135) < 1e-5, "ATC_RAT_RLL_P default 0.135")

    -- SET 16-char arbitrary param (RAM only, save=0)
    local _, st2, v2 = param_set("AHRS_ORIENTATION", 0, 0, 2)
    assert_eq(st2, 1, "SET 16-char param OK")
    assert_eq(math.floor(v2 + 0.5), 0)
    assert_eq(param.last_write_saved, false, "save=0 uses param:set")

    -- SET PSC_D_VEL_P = 10.25 (Flash, save=1)
    local _, st3, v3 = param_set("PSC_D_VEL_P", 10.25, 1, 3)
    assert_eq(st3, 1, "SET OK")
    assert_true(math.abs(v3 - 10.25) < 1e-5)
    assert_eq(param.last_write_saved, true, "save=1 uses param:set_and_save")

    -- Reject unknown parameter (NOT_FOUND = 0)
    local _, st4 = param_get("DOES_NOT_EXIST", 4)
    assert_eq(st4, 0, "Unknown param rejected with NOT_FOUND (0)")
end)

run_case("AHRS IMU Telemetry Streaming (ID 180 -> 181..184)", function()
    ahrs:set_state(math.rad(-12.34), math.rad(5.67), math.rad(179.50),
                   math.rad(15.5), math.rad(-22.3), math.rad(0.8),
                   0.25, -1.50, -9.81, true)

    -- Enable 10 Hz streaming (Att + Gyro + Accel)
    CAN.dev1:push_rx(180, {10, 7})
    update()
    local f_cfg = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f_cfg ~= nil and f_cfg:id_signed() == 181 and f_cfg:data(0) == 10 and f_cfg:data(1) == 7, "Config ACK [10, 7]")

    local f_att = table.remove(CAN.dev1.tx_queue, 1)
    local f_gyro = table.remove(CAN.dev1.tx_queue, 1)
    local f_acc = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f_att ~= nil and f_att:id_signed() == 182 and f_att:dlc() == 7, "7-byte Attitude frame")
    assert_true(f_gyro ~= nil and f_gyro:id_signed() == 183 and f_gyro:dlc() == 6, "6-byte Gyro frame")
    assert_true(f_acc ~= nil and f_acc:id_signed() == 184 and f_acc:dlc() == 6, "6-byte Accel frame")

    local r, p, y = string.unpack("<hhh", string.char(f_att:data(0), f_att:data(1), f_att:data(2), f_att:data(3), f_att:data(4), f_att:data(5)))
    assert_true(math.abs(r / 100.0 - (-12.34)) <= 0.02, "Roll decoded")
    assert_true(math.abs(p / 100.0 - 5.67) <= 0.02, "Pitch decoded")
    assert_true(math.abs(y / 100.0 - 179.50) <= 0.02, "Yaw decoded")
    assert_eq(f_att:data(6), 1, "AHRS healthy")

    local gx, gy, gz = string.unpack("<hhh", string.char(f_gyro:data(0), f_gyro:data(1), f_gyro:data(2), f_gyro:data(3), f_gyro:data(4), f_gyro:data(5)))
    assert_true(math.abs(gx / 100.0 - 15.5) <= 0.02, "Gyro X decoded")
    assert_true(math.abs(gy / 100.0 - (-22.3)) <= 0.02, "Gyro Y decoded")

    local ax, ay, az = string.unpack("<hhh", string.char(f_acc:data(0), f_acc:data(1), f_acc:data(2), f_acc:data(3), f_acc:data(4), f_acc:data(5)))
    assert_true(math.abs(az / 100.0 - (-9.81)) <= 0.02, "Accel Z decoded")

    -- Disable streaming
    CAN.dev1:push_rx(180, {0, 7})
    update()
    CAN.dev1.tx_queue = {}
    mock.advance_time(500)
    update()
    assert_eq(#CAN.dev1.tx_queue, 0, "No IMU frames after disable")
end)

run_case("Safety Guards, Actual Arm Mode, Yaw Wrap & IMU Idle Pause", function()
    -- Actual mode reported on ID 61 when mode change is rejected
    vehicle._mode = 0
    vehicle.mode_change_allowed = false
    CAN.dev1:push_rx(60, {2})
    update()
    local fa = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(fa ~= nil and fa:id_signed() == 61 and fa:data(0) == 1 and fa:data(1) == 0, "Actual mode 0 reported")

    -- Expanded armed guards reject SERVO1_REVERSED & AHRS_ORIENTATION
    local _, st_rev = param_set("SERVO1_REVERSED", 1, 1, 1)
    local _, st_ori = param_set("AHRS_ORIENTATION", 0, 1, 2)
    assert_eq(st_rev, 4, "SERVO1_REVERSED blocked while armed")
    assert_eq(st_ori, 4, "AHRS_ORIENTATION blocked while armed")

    -- Yaw 350 deg wraps to -10 deg and IMU stream pauses after 15s silence
    CAN.dev1:push_rx(70, {})
    update()
    CAN.dev1.tx_queue = {}
    ahrs:set_state(0.0, 0.0, math.rad(350.0), 0, 0, 0, 0, 0, -9.81, true)
    CAN.dev1:push_rx(180, {10, 1})
    update()
    table.remove(CAN.dev1.tx_queue, 1) -- config ACK
    local fatt = table.remove(CAN.dev1.tx_queue, 1)
    local _, _, y = string.unpack("<hhh", string.char(fatt:data(0), fatt:data(1), fatt:data(2), fatt:data(3), fatt:data(4), fatt:data(5)))
    assert_true(math.abs(y / 100.0 - (-10.0)) <= 0.05, "350 deg yaw wrapped to -10 deg")

    -- Keep-alive via RX_HEALTH [2] keeps IMU streaming alive, then 15s silence pauses it
    mock.advance_time(10000)
    CAN.dev1:push_rx(40, {2})
    update()
    local fkeep = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(fkeep ~= nil and fkeep:id_signed() == 182, "IMU stream kept alive by RX_HEALTH [2]")
    CAN.dev1.tx_queue = {}

    mock.advance_time(15100)
    update()
    assert_eq(#CAN.dev1.tx_queue, 0, "IMU stream paused after 15s silence")

    -- Disable IMU stream before subsequent TX-queue assertions
    CAN.dev1:push_rx(180, {0, 7})
    update()
    CAN.dev1.tx_queue = {}

    -- Motor test aborts without arming if MANUAL mode (19) entry fails
    vehicle._mode = 0
    vehicle.mode_change_allowed = false
    CAN.dev1:push_rx(170, {160, 128, 128, 128, 128, 128, 50})
    update()
    local fmt = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(fmt ~= nil and fmt:id_signed() == 171 and fmt:data(0) == 0, "Motor test rejected if MANUAL mode fails")
    assert_eq(arming:is_armed(), false, "Must not arm when MANUAL mode entry fails")
    vehicle.mode_change_allowed = true

    -- Auto-surface heave compensates for 50% speed limit (1600 us RC3 -> 1550 us physical)
    param_set("MOT_PWM_MIN", 1300, 1, 3)
    param_set("MOT_PWM_MAX", 1700, 1, 4)
    CAN.dev1:push_rx(60, {0})
    update()
    CAN.dev1.tx_queue = {}
    for _ = 1, 3 do
        mock.advance_time(2000)
        update()
    end
    assert_eq(rc:get_channel(3).override_pwm, 1600, "Auto-surface RC3 compensated to 1600 us at 50% speed limit")
end)

print(string.rep("=", 72))
print(string.format("Pure Lua Test Results: %d PASSED, %d FAILED", passed, failed))
print(string.rep("=", 72))
if failed > 0 then os.exit(1) end
