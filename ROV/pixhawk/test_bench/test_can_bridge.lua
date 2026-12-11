-- test_can_bridge.lua
-- Standalone Pure-Lua Test Runner for can_bridge.lua
-- Target: Pixhawk 4 / ArduSub 4.7.3+
-- Usage: lua test_can_bridge.lua (or inside ArduPilot SITL)
-- Project: UStall ROV 2026

local script_dir = TEST_SCRIPT_DIR or "./"
if not TEST_SCRIPT_DIR and debug and debug.getinfo then
    local info = debug.getinfo(1, "S")
    if info and info.source and info.source:sub(1, 1) == "@" then
        script_dir = info.source:sub(2):match("(.*[/\\])") or "./"
    end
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

run_case("Mode Switch with 0-Byte Drive Frame Preserves RC Overrides", function()
    CAN.dev1:push_rx(60, {0})
    update()
    CAN.dev1:push_rx(100, {255, 127, 127, 127, 127, 127})
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1900, "RC5 Forward active")
    assert_eq(vehicle:get_mode(), 0, "Mode STABILIZE")

    -- 0-byte frame on ID 110 switches to ALT_HOLD without neutralizing RC5
    CAN.dev1:push_rx(110, {})
    update()
    assert_eq(vehicle:get_mode(), 2, "Switched to ALT_HOLD")
    assert_eq(rc:get_channel(5).override_pwm, 1900, "RC5 Forward preserved (no neutral glitch)")

    -- Legacy removed IDs (50, 80, 160) produce no replies
    CAN.dev1.tx_queue = {}
    CAN.dev1:push_rx(50, {})
    CAN.dev1:push_rx(80, {})
    CAN.dev1:push_rx(160, {20})
    update()
    assert_eq(#CAN.dev1.tx_queue, 0, "Legacy IDs 50/80/160 ignored")
end)

run_case("Arm Thrusters (ID 60 -> 61, Mode 0)", function()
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

run_case("Pilot Drive Stabilize Mode (ID 100 -> RC Overrides)", function()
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

run_case("Pilot Drive Depth Hold Mode (ID 110 -> Mode 2 ALT_HOLD)", function()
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

run_case("Disarm Thrusters Releases RC Overrides (ID 70)", function()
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

run_case("Remapped ESC Port Routes Motor Test Correctly (SERVO2=33)", function()
    local _, st1 = param_set("SERVO2_FUNCTION", 33, 1, 1)
    local _, st2 = param_set("SERVO1_FUNCTION", 34, 1, 2)
    assert_eq(st1, 1)
    assert_eq(st2, 1)
    CAN.dev1.tx_queue = {}

    -- Pulse M1 (now mapped to OUT2 / channel index 1)
    CAN.dev1:push_rx(170, {160, 128, 128, 128, 128, 128, 50})
    update()
    assert_true(SRV_Channels.outputs[1] ~= nil and SRV_Channels.outputs[1].pwm > 1550, "M1 routed to OUT2 (chan 1)")
    assert_eq(SRV_Channels.outputs[0].pwm, 1500, "OUT1 (M2) remains neutral")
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

    -- Verify max rate clamping at 50 Hz (20 ms interval)
    CAN.dev1.tx_queue = {}
    CAN.dev1:push_rx(180, {100, 1})
    update()
    local f_cfg50 = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f_cfg50 ~= nil and f_cfg50:id_signed() == 181 and f_cfg50:data(0) == 50 and f_cfg50:data(1) == 1, "Config clamped to [50, 1]")
    local f_att50_1 = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f_att50_1 ~= nil and f_att50_1:id_signed() == 182, "Immediate 50 Hz attitude frame")
    CAN.dev1.tx_queue = {}
    mock.advance_time(10)
    update()
    assert_eq(#CAN.dev1.tx_queue, 0, "No 50 Hz frame at 10 ms")
    mock.advance_time(10)
    update()
    local f_att50_2 = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f_att50_2 ~= nil and f_att50_2:id_signed() == 182, "50 Hz attitude frame at 20 ms")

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

run_case("Initial Load & GCS Greeting", function()
    local saw_loaded = false
    local saw_ready = false
    for _, m in ipairs(gcs.messages) do
        if m.text:find("ROV CAN bridge", 1, true) and m.text:find("loaded", 1, true) then
            saw_loaded = true
        end
        if m.text:find("driver ready on", 1, true) then
            saw_ready = true
        end
    end
    assert_true(saw_loaded, "GCS greeting message expected")
    assert_true(saw_ready, "CAN driver ready message expected")
end)

run_case("Watchdog Recovery on New Drive Frame", function()
    CAN.dev1:push_rx(60, {0})
    update()
    CAN.dev1:push_rx(100, {255, 127, 127, 127, 127, 127})
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1900)

    mock.advance_time(600)
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1500, "Watchdog neutralized RC5")

    -- New drive frame immediately clears watchdog and restores control
    mock.advance_time(20)
    CAN.dev1:push_rx(100, {0, 127, 127, 127, 127, 127})
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1100, "RC5 resumed after watchdog")
end)

run_case("Long-Run Streaming Heap Stability (500 Ticks)", function()
    CAN.dev1:push_rx(60, {0})
    update()
    CAN.dev1.tx_queue = {}

    collectgarbage("collect")
    local mem_before = collectgarbage("count")
    for i = 1, 500 do
        mock.advance_time(10)
        CAN.dev1:push_rx(100, {127 + (i % 50), 127, 127, 127, 127, 127})
        update()
        CAN.dev1.tx_queue = {}
    end
    collectgarbage("collect")
    local mem_after = collectgarbage("count")
    assert_true((mem_after - mem_before) < 5.0, "Memory growth must stay negligible (< 5 KB)")
end)

run_case("Mode Switch Retry After 1s When Initially Rejected", function()
    CAN.dev1:push_rx(60, {0})
    update()
    assert_eq(vehicle:get_mode(), 0)

    -- Block mode switch initially (e.g. Bar30 sensor delay)
    vehicle.mode_change_allowed = false
    CAN.dev1:push_rx(110, {127, 127, 127, 127, 127, 127})
    update()
    assert_eq(vehicle:get_mode(), 0, "Mode stays 0 while rejected")

    -- Re-allow mode switch; retry must stay throttled before 1000 ms, then succeed at >= 1000 ms
    vehicle.mode_change_allowed = true
    mock.advance_time(200)
    CAN.dev1:push_rx(110, {127, 127, 127, 127, 127, 127})
    update()
    assert_eq(vehicle:get_mode(), 0, "Retry throttled inside 1000 ms window")

    mock.advance_time(900)
    CAN.dev1:push_rx(110, {127, 127, 127, 127, 127, 127})
    update()
    assert_eq(vehicle:get_mode(), 2, "Mode switch succeeded on 1s retry")
end)

run_case("Drive Frames Ignored During Active Motor Test", function()
    CAN.dev1:push_rx(170, {160, 128, 128, 128, 128, 128, 100})
    update()
    assert_eq(vehicle:get_mode(), 19, "In MANUAL during motor test")

    mock.advance_time(100)
    CAN.dev1:push_rx(100, {255, 255, 255, 255, 255, 255})
    update()
    assert_eq(vehicle:get_mode(), 19, "Drive frame must not change mode during motor test")
    assert_eq(rc:get_channel(5).override_pwm, 1500, "Drive frame must not override RC5 during motor test")
end)

run_case("Dynamic RCMAP Auto-Detection (Custom Channel Map)", function()
    -- Remap Forward->RC1, Lateral->RC2, Throttle->RC4, Yaw->RC3, Pitch->RC5, Roll->RC6
    param_set("RCMAP_FORWARD", 1, 1, 1)
    param_set("RCMAP_LATERAL", 2, 1, 2)
    param_set("RCMAP_THROTTLE", 4, 1, 3)
    param_set("RCMAP_YAW", 3, 1, 4)
    param_set("RCMAP_PITCH", 5, 1, 5)
    param_set("RCMAP_ROLL", 6, 1, 6)

    CAN.dev1:push_rx(60, {0})
    update()
    CAN.dev1:push_rx(100, {255, 0, 255, 0, 127, 127})
    update()
    assert_eq(rc:get_channel(1).override_pwm, 1900, "Custom RCMAP_FORWARD=1")
    assert_eq(rc:get_channel(2).override_pwm, 1100, "Custom RCMAP_LATERAL=2")
    assert_eq(rc:get_channel(4).override_pwm, 1900, "Custom RCMAP_THROTTLE=4")
    assert_eq(rc:get_channel(3).override_pwm, 1100, "Custom RCMAP_YAW=3")
end)

run_case("Concurrent Overlapping Motor Test Rejected Cleanly", function()
    CAN.dev1:push_rx(170, {160, 128, 128, 128, 128, 128, 100})
    update()
    CAN.dev1.tx_queue = {}

    mock.advance_time(100)
    CAN.dev1:push_rx(170, {128, 160, 128, 128, 128, 128, 50})
    update()
    local f = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f ~= nil and f:id_signed() == 171 and f:data(0) == 0, "Overlapping motor test must return 0")
    assert_eq(SRV_Channels.outputs[1].pwm, 1500, "Second motor must remain neutral")
end)

run_case("Heartbeat ACK Idle Keep-Alive & 30s Max Auto-Surface Disarm", function()
    CAN.dev1:push_rx(60, {0})
    update()
    CAN.dev1.tx_queue = {}

    -- Reply to 3 consecutive pings with ID 40 [2] while idle -> must NOT auto-surface
    for _ = 1, 3 do
        mock.advance_time(2000)
        update()
        local p = table.remove(CAN.dev1.tx_queue, 1)
        assert_true(p ~= nil and p:id_signed() == 41 and p:data(0) == 2, "Heartbeat ping sent")
        CAN.dev1:push_rx(40, {2})
        update()
        assert_eq(rc:get_channel(3).override_pwm, 1500, "Idle ACK keeps heave neutral")
    end

    -- Now stop replying -> 2 missed pings trigger auto-surface, then 30s max duration disarms
    for _ = 1, 3 do
        mock.advance_time(2000)
        update()
    end
    assert_eq(rc:get_channel(3).override_pwm, 1550, "Auto-surface active")

    mock.advance_time(30000)
    update()
    assert_eq(arming:is_armed(), false, "Disarmed after 30s max surface duration")
    assert_eq(rc:get_channel(3).override_pwm, 0, "RC overrides released after auto-surface disarm")
end)

run_case("Motor Test Failure Restores Prior Mode & Disarms", function()
    vehicle._mode = 2 -- ALT_HOLD before test
    -- 1. Arm failure during motor test
    arming.arm_allowed = false
    CAN.dev1:push_rx(170, {160, 128, 128, 128, 128, 128, 50})
    update()
    local f1 = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f1 ~= nil and f1:id_signed() == 171 and f1:data(0) == 0, "Arm failure returns 0")
    assert_eq(arming:is_armed(), false, "Remains disarmed")
    assert_eq(vehicle:get_mode(), 2, "Restored ALT_HOLD mode after arm failure")
    arming.arm_allowed = true

    -- 2. SRV_Channels output error during motor test
    SRV_Channels.fail_output = true
    CAN.dev1:push_rx(170, {160, 128, 128, 128, 128, 128, 50})
    update()
    local f2 = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(f2 ~= nil and f2:id_signed() == 171 and f2:data(0) == 0, "Output failure returns 0")
    assert_eq(arming:is_armed(), false, "Disarmed after output failure")
    assert_eq(vehicle:get_mode(), 2, "Restored ALT_HOLD mode after output failure")
    SRV_Channels.fail_output = false
end)

run_case("External GCS Arm Resets Watchdog & Heartbeat Timers Cleanly", function()
    -- Advance time while disarmed so old timestamps are stale
    mock.advance_time(10000)
    arming._armed = true
    CAN.dev1.tx_queue = {}
    update()

    -- Immediately after external arm, watchdog must not trip and no heartbeat should fire yet
    assert_eq(rc:get_channel(5).override_pwm, 0, "No false watchdog override on external arm")
    assert_eq(#CAN.dev1.tx_queue, 0, "No immediate heartbeat burst on external arm")

    -- After 600 ms with no CAN drive frames, watchdog trips cleanly
    mock.advance_time(600)
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1500, "Watchdog trips cleanly after 500 ms")
end)

run_case("External GCS Disarm Cancels Active Motor Test", function()
    vehicle._mode = 2 -- ALT_HOLD before test
    CAN.dev1:push_rx(170, {160, 128, 128, 128, 128, 128, 100})
    update()
    assert_eq(arming:is_armed(), true)
    assert_eq(vehicle:get_mode(), 19, "Entered MANUAL for motor test")
    CAN.dev1.tx_queue = {}

    -- External disarm mid-test
    mock.advance_time(200)
    arming._armed = false
    update()
    assert_eq(SRV_Channels.outputs[0].pwm, 1500, "Motor output neutralized on external disarm")
    assert_eq(vehicle:get_mode(), 2, "Restored ALT_HOLD mode on external mid-test disarm")

    -- Advance past original test duration -> must NOT emit stale ID 171 completion
    mock.advance_time(1000)
    update()
    assert_eq(#CAN.dev1.tx_queue, 0, "No stale ID 171 after external disarm")
end)

run_case("Health Ping Masking & Mode Restore During Disarmed Motor Test", function()
    vehicle._mode = 2 -- ALT_HOLD before test, disarmed
    CAN.dev1:push_rx(170, {160, 128, 128, 128, 128, 128, 100})
    update()
    assert_eq(arming:is_armed(), true, "Physically armed during bench test")
    assert_eq(vehicle:get_mode(), 19, "Physically in MANUAL during bench test")
    CAN.dev1.tx_queue = {}

    -- Health probe during disarmed motor test must mask transient arm/MANUAL state
    CAN.dev1:push_rx(40, {})
    update()
    local h = table.remove(CAN.dev1.tx_queue, 1)
    assert_true(h ~= nil and h:id_signed() == 41 and h:dlc() == 3, "Health reply sent")
    assert_eq(h:data(0), 1, "GUI probe marker")
    assert_eq(h:data(1), 0, "Masked armed=0 during disarmed bench test")
    assert_eq(h:data(2), 2, "Reported saved ALT_HOLD mode during disarmed bench test")

    -- Emergency ID 70 disarm mid-test must restore saved ALT_HOLD mode
    CAN.dev1.tx_queue = {}
    CAN.dev1:push_rx(70, {})
    update()
    assert_eq(arming:is_armed(), false, "Disarmed")
    assert_eq(vehicle:get_mode(), 2, "Restored ALT_HOLD mode on ID 70 mid-test disarm")
end)

run_case("Jetson MS5837-02BA External Water Baro Ingestion (RX ID 185)", function()
    local function pack_baro_185(depth_cm, press_dmbar, temp_cc, status)
        local d = depth_cm < 0 and (depth_cm + 65536) or depth_cm
        local t = temp_cc < 0 and (temp_cc + 65536) or temp_cc
        return {
            d % 256, math.floor(d / 256),
            press_dmbar % 256, math.floor(press_dmbar / 256),
            t % 256, math.floor(t / 256),
            status
        }
    end

    -- Establish topside GUI on CAN1
    CAN.dev1:push_rx(40, {})
    update()
    CAN.dev1.tx_queue = {}

    -- 1. Valid healthy Jetson frame on CAN2: 2.45 m, 1253.6 mbar (125360 Pa), 18.75 C
    CAN.dev2:push_rx(185, pack_baro_185(245, 12536, 1875, 1))
    update()
    assert_eq(baro._ext_write_count, 1, "Injected 1 external water baro sample")
    assert_true(math.abs(baro._last_ext_pa - 125360.0) < 0.01, "Pressure converted to 125360 Pa")
    assert_true(math.abs(baro._last_ext_temp_c - 18.75) < 0.001, "Temperature converted to 18.75 C")

    -- Must NOT hijack active_can_dev away from CAN1
    CAN.dev1:push_rx(40, {})
    update()
    assert_eq(#CAN.dev1.tx_queue, 1, "Health reply still routed to CAN1")
    assert_eq(#CAN.dev2.tx_queue, 0, "CAN2 Jetson ID 185 did not hijack active port")

    -- 2. Negative temperature (cold water test, -1.25 C) and near-2-bar flag (status=3)
    CAN.dev1:push_rx(185, pack_baro_185(920, 19152, -125, 3))
    update()
    assert_eq(baro._ext_write_count, 2, "Injected 2nd sample with status=3")
    assert_true(math.abs(baro._last_ext_pa - 191520.0) < 0.01, "Pressure 191520 Pa")
    assert_true(math.abs(baro._last_ext_temp_c - (-1.25)) < 0.001, "Signed negative temp -1.25 C")

    -- 3. Unhealthy (status=0), out-of-range pressure (50 mbar), out-of-range temp (-30 C / +95 C), and short DLC frames must be ignored
    CAN.dev1:push_rx(185, pack_baro_185(100, 11100, 2000, 0))
    CAN.dev1:push_rx(185, pack_baro_185(0, 500, 2000, 1))
    CAN.dev1:push_rx(185, pack_baro_185(100, 11100, -3000, 1))
    CAN.dev1:push_rx(185, pack_baro_185(100, 11100, 9500, 1))
    CAN.dev1:push_rx(185, {0, 0, 0, 0, 0, 0})
    update()
    assert_eq(baro._ext_write_count, 2, "Unhealthy / out-of-range / short ID 185 frames ignored")

    -- 4. Jetson ID 185 traffic must NOT prevent topside IMU idle pause or tether heartbeat timeout
    CAN.dev1:push_rx(180, {10, 7})
    update()
    CAN.dev1.tx_queue = {}
    for _ = 1, 16 do
        mock.advance_time(1000)
        CAN.dev2:push_rx(185, pack_baro_185(100, 11100, 2000, 1))
        update()
    end
    CAN.dev1.tx_queue = {}
    mock.advance_time(200)
    update()
    assert_eq(#CAN.dev1.tx_queue, 0, "IMU stream still auto-paused after 15s despite ongoing Jetson ID 185")
end)

run_case("MOT_PWM_MAX=1500 Neutral Guard & Auto-Surface Disarm Retry Rate-Limiting", function()
    -- 1. MOT_PWM_MAX = 1500 / MOT_PWM_MIN = 1500 must be treated as 0% speed limit (neutral), NOT 100%
    local _, st1 = param_set("MOT_PWM_MIN", 1500.0, 1, 1)
    local _, st2 = param_set("MOT_PWM_MAX", 1500.0, 1, 2)
    assert_eq(st1, 1, "MOT_PWM_MIN set OK")
    assert_eq(st2, 1, "MOT_PWM_MAX set OK")

    CAN.dev1:push_rx(60, {0})
    update()
    assert_eq(arming:is_armed(), true, "Armed with MOT_PWM_MAX=1500")

    CAN.dev1:push_rx(100, {255, 255, 255, 255, 255, 255})
    update()
    assert_eq(rc:get_channel(5).override_pwm, 1500, "Forward stays neutral at MOT_PWM_MAX=1500")
    assert_eq(rc:get_channel(3).override_pwm, 1500, "Throttle stays neutral at MOT_PWM_MAX=1500")

    -- 2. Auto-surface max duration disarm failure must neutralize controls and rate-limit retries (not 100 Hz spam)
    arming.disarm_allowed = false
    -- Trigger 2 missed heartbeats -> auto-surface starts
    mock.advance_time(2000); update()
    mock.advance_time(2000); update()
    mock.advance_time(2000); update()
    -- Advance past 30 s max auto-surface duration
    gcs:clear()
    mock.advance_time(30000); update()
    assert_eq(arming:is_armed(), true, "Still armed when disarm fails")
    assert_eq(rc:get_channel(3).override_pwm, 1500, "Throttle neutralized after failed auto-surface disarm")
    local msgs_first = #gcs.messages
    assert_true(msgs_first >= 1, "Logged disarm failure once")

    -- Next 10 ticks (100 ms) must NOT spam GCS
    for _ = 1, 10 do
        mock.advance_time(10)
        update()
    end
    assert_eq(#gcs.messages, msgs_first, "No 100 Hz GCS spam during disarm retry cooldown")

    -- After 1 s cooldown with disarm allowed, vehicle disarms cleanly
    arming.disarm_allowed = true
    mock.advance_time(1000)
    update()
    assert_eq(arming:is_armed(), false, "Disarmed cleanly on retry once allowed")
end)

print(string.rep("=", 72))
print(string.format("Pure Lua Test Results: %d PASSED, %d FAILED", passed, failed))
print(string.rep("=", 72))
TEST_FAILED_COUNT = failed
if failed > 0 and not TEST_NO_OS_EXIT then os.exit(1) end
