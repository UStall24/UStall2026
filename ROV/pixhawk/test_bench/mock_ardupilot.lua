-- mock_ardupilot.lua
-- Comprehensive ArduPilot / ArduSub Lua Scripting Environment Mock for Testing
-- Project: UStall ROV 2026

local M = {}

M.sim_time_ms = 1000

function M.advance_time(ms)
    M.sim_time_ms = M.sim_time_ms + ms
end

function M.set_time(ms)
    M.sim_time_ms = ms
end

-- 32-bit unsigned integer simulation
function uint32_t(val)
    local v = 0
    if type(val) == "table" and val._val then
        v = val._val
    elseif type(val) == "number" then
        v = math.floor(val)
    end
    v = v % 0x100000000
    local obj = { _val = v }
    function obj:toint()
        return math.floor(self._val)
    end
    setmetatable(obj, {
        __tostring = function(self) return tostring(math.floor(self._val)) end,
        __eq = function(a, b)
            local va = (type(a) == "table" and a._val) or a
            local vb = (type(b) == "table" and b._val) or b
            return va == vb
        end
    })
    return obj
end

function millis()
    return uint32_t(M.sim_time_ms)
end

-- GCS Mock
gcs = {
    messages = {},
    send_text = function(self, severity, text)
        table.insert(self.messages, { severity = severity, text = tostring(text), time = M.sim_time_ms })
    end,
    clear = function(self)
        self.messages = {}
    end
}

-- CANFrame Mock
local CANFrame_mt = {}
CANFrame_mt.__index = CANFrame_mt

function CANFrame()
    local self = {
        _id = 0,
        _dlc = 0,
        _data = {0, 0, 0, 0, 0, 0, 0, 0},
        _is_ext = false,
        _is_err = false,
        _is_rtr = false,
    }
    return setmetatable(self, CANFrame_mt)
end

function CANFrame_mt:id(new_id)
    if new_id ~= nil then
        if type(new_id) == "table" and new_id._val then
            self._id = new_id._val
        else
            self._id = math.floor(new_id)
        end
    end
    return uint32_t(self._id)
end

function CANFrame_mt:id_signed()
    return math.floor(self._id)
end

function CANFrame_mt:dlc(new_dlc)
    if new_dlc ~= nil then
        self._dlc = new_dlc
    end
    return self._dlc
end

function CANFrame_mt:data(idx, new_val)
    if new_val ~= nil then
        self._data[idx + 1] = new_val
    end
    return self._data[idx + 1] or 0
end

function CANFrame_mt:isExtended()
    return self._is_ext
end

function CANFrame_mt:isErrorFrame()
    return self._is_err
end

function CANFrame_mt:isRemoteTransmissionRequest()
    return self._is_rtr
end

-- CAN Device Mock
local MockCANDevice_mt = {}
MockCANDevice_mt.__index = MockCANDevice_mt

function MockCANDevice(name)
    local self = {
        name = name,
        rx_queue = {},
        tx_queue = {},
    }
    return setmetatable(self, MockCANDevice_mt)
end

function MockCANDevice_mt:read_frame()
    if #self.rx_queue > 0 then
        return table.remove(self.rx_queue, 1)
    end
    return nil
end

function MockCANDevice_mt:write_frame(frame, timeout_us)
    local copy = CANFrame()
    copy:id(frame:id_signed())
    copy:dlc(frame:dlc())
    for i = 0, frame:dlc() - 1 do
        copy:data(i, frame:data(i))
    end
    table.insert(self.tx_queue, copy)
    return true
end

function MockCANDevice_mt:push_rx(id, data_bytes, is_ext, is_err, is_rtr)
    local f = CANFrame()
    f:id(id)
    f._is_ext = is_ext or false
    f._is_err = is_err or false
    f._is_rtr = is_rtr or false
    local len = data_bytes and #data_bytes or 0
    f:dlc(len)
    for i = 1, len do
        f:data(i - 1, data_bytes[i])
    end
    table.insert(self.rx_queue, f)
end

function MockCANDevice_mt:clear()
    self.rx_queue = {}
    self.tx_queue = {}
end

CAN = {
    dev1 = MockCANDevice("CAN1"),
    dev2 = MockCANDevice("CAN2"),
    get_device = function(self, buf_size)
        return self.dev1
    end,
    get_device2 = function(self, buf_size)
        return self.dev2
    end,
}

-- RC Channel Mock
local RCChannel_mt = {}
RCChannel_mt.__index = RCChannel_mt

function RCChannel(ch_num)
    return setmetatable({ ch_num = ch_num, override_pwm = 0 }, RCChannel_mt)
end

function RCChannel_mt:set_override(pwm)
    self.override_pwm = pwm
end

rc = {
    channels = {},
    get_channel = function(self, ch_num)
        if not self.channels[ch_num] then
            self.channels[ch_num] = RCChannel(ch_num)
        end
        return self.channels[ch_num]
    end
}

-- SRV_Channels Mock
SRV_Channels = {
    outputs = {}, -- chan (0-indexed) -> { pwm = ..., timeout_ms = ... }
    fail_output = false,
    find_channel = function(self, func_num)
        -- Look up live SERVO1..6_FUNCTION parameters first (mirrors real ArduSub)
        if param and param.get then
            for port = 1, 6 do
                local fn = param:get("SERVO" .. tostring(port) .. "_FUNCTION")
                if fn and math.floor(fn) == func_num then
                    return port - 1
                end
            end
        end
        if func_num >= 33 and func_num <= 38 then
            return func_num - 33
        end
        return false
    end,
    set_output_pwm_chan_timeout = function(self, chan, pwm, timeout_ms)
        if self.fail_output then
            error("simulated SRV_Channels output error")
        end
        self.outputs[chan] = { pwm = pwm, timeout_ms = timeout_ms, timestamp = M.sim_time_ms }
    end
}

-- Arming Mock
arming = {
    _armed = false,
    arm_allowed = true,
    disarm_allowed = true,
    is_armed = function(self)
        return self._armed
    end,
    arm = function(self)
        if not self.arm_allowed then return false end
        self._armed = true
        return true
    end,
    disarm = function(self)
        if not self.disarm_allowed then return false end
        self._armed = false
        return true
    end
}

-- Vehicle Mock
vehicle = {
    _mode = 0, -- 0 = STABILIZE
    mode_change_allowed = true,
    get_mode = function(self)
        return self._mode
    end,
    set_mode = function(self, mode)
        if not self.mode_change_allowed then return false end
        self._mode = mode
        return true
    end
}

-- Vector3f Mock (used by ahrs:get_gyro / ahrs:get_accel)
local function MockVector3f(x, y, z)
    return {
        _x = x or 0.0,
        _y = y or 0.0,
        _z = z or 0.0,
        x = function(self) return self._x end,
        y = function(self) return self._y end,
        z = function(self) return self._z end,
    }
end

-- AHRS Mock (Attitude, Gyro, Accel, Health)
ahrs = {
    _roll_rad  = 0.0,
    _pitch_rad = 0.0,
    _yaw_rad   = 0.0,
    _gyro      = MockVector3f(0.0, 0.0, 0.0),
    _accel     = MockVector3f(0.0, 0.0, -9.81),
    _healthy   = true,
    get_roll_rad  = function(self) return self._roll_rad end,
    get_pitch_rad = function(self) return self._pitch_rad end,
    get_yaw_rad   = function(self) return self._yaw_rad end,
    get_gyro      = function(self) return self._gyro end,
    get_accel     = function(self) return self._accel end,
    healthy       = function(self) return self._healthy end,
    set_state     = function(self, roll_rad, pitch_rad, yaw_rad, gx, gy, gz, ax, ay, az, healthy)
        self._roll_rad  = roll_rad or 0.0
        self._pitch_rad = pitch_rad or 0.0
        self._yaw_rad   = yaw_rad or 0.0
        self._gyro._x, self._gyro._y, self._gyro._z = gx or 0.0, gy or 0.0, gz or 0.0
        self._accel._x, self._accel._y, self._accel._z = ax or 0.0, ay or 0.0, az or -9.81
        if healthy ~= nil then self._healthy = healthy end
    end
}

-- Barometer / Depth Sensor Mock (AP_Baro_Scripting external water baro)
baro = {
    _altitude_m      = 0.0,       -- negative underwater in ArduSub
    _pressure_pa     = 101325.0,  -- 1013.25 mbar surface
    _temp_c          = 20.0,
    _healthy         = true,
    _ext_write_count = 0,
    _last_ext_pa     = nil,
    _last_ext_temp_c = nil,
    get_altitude             = function(self) return self._altitude_m end,
    get_pressure             = function(self) return self._pressure_pa end,
    get_external_temperature = function(self) return self._temp_c end,
    get_temperature          = function(self) return self._temp_c end,
    healthy                  = function(self) return self._healthy end,
    handle_external_water    = function(self, pressure_pa, temp_c)
        self._pressure_pa     = pressure_pa
        self._temp_c          = temp_c
        self._last_ext_pa     = pressure_pa
        self._last_ext_temp_c = temp_c
        self._ext_write_count = self._ext_write_count + 1
        return true
    end,
    set_state                = function(self, altitude_m, pressure_pa, temp_c, healthy)
        self._altitude_m      = altitude_m or 0.0
        self._pressure_pa     = pressure_pa or 101325.0
        self._temp_c          = temp_c or 20.0
        self._ext_write_count = 0
        self._last_ext_pa     = nil
        self._last_ext_temp_c = nil
        if healthy ~= nil then self._healthy = healthy end
    end
}

-- Parameter Mock
param = {
    params = {
        RCMAP_FORWARD   = 5,
        RCMAP_LATERAL   = 6,
        RCMAP_THROTTLE  = 3,
        RCMAP_YAW       = 4,
        RCMAP_PITCH     = 1,
        RCMAP_ROLL      = 2,
        MOT_1_DIRECTION = 1,
        MOT_2_DIRECTION = 1,
        MOT_3_DIRECTION = 1,
        MOT_4_DIRECTION = 1,
        MOT_5_DIRECTION = 1,
        MOT_6_DIRECTION = 1,
        MOT_PWM_MIN     = 1100,
        MOT_PWM_MAX     = 1900,
        SERVO1_FUNCTION = 33,
        SERVO2_FUNCTION = 34,
        SERVO3_FUNCTION = 35,
        SERVO4_FUNCTION = 36,
        SERVO5_FUNCTION = 37,
        SERVO6_FUNCTION = 38,
        SCR_USER1       = 0,
        SCR_USER2       = 0,
        SCR_USER3       = 0,
        SCR_USER4       = 0,
        SCR_USER5       = 0,
        SCR_USER6       = 0,
        -- Attitude & Depth Hold PID defaults (matching default.params)
        ATC_ANG_RLL_P    = 6.0,
        ATC_RAT_RLL_P    = 0.135,
        ATC_RAT_RLL_I    = 0.09,
        ATC_RAT_RLL_D    = 0.0036,
        ATC_RAT_RLL_IMAX = 0.444,
        ATC_ANG_PIT_P    = 6.0,
        ATC_RAT_PIT_P    = 0.135,
        ATC_RAT_PIT_I    = 0.09,
        ATC_RAT_PIT_D    = 0.0036,
        ATC_RAT_PIT_IMAX = 0.444,
        ATC_ANG_YAW_P    = 6.0,
        ATC_RAT_YAW_P    = 0.18,
        ATC_RAT_YAW_I    = 0.018,
        ATC_RAT_YAW_D    = 0.0,
        ATC_RAT_YAW_IMAX = 0.222,
        PSC_D_POS_P      = 3.0,
        PSC_D_VEL_P      = 8.0,
        PSC_D_VEL_I      = 0.0,
        PSC_D_VEL_D      = 0.0,
        PSC_D_ACC_P      = 0.05,
        PSC_D_ACC_I      = 0.01,
        PSC_D_ACC_D      = 0.0,
        -- General ArduSub params for arbitrary param read/write tests
        MOT_SAFE_DISARM  = 0,
        BARO_PROBE_EXT   = 768,
        AHRS_ORIENTATION = 4,
        FRAME_CONFIG     = 7,
        CUST_ROT_ENABLE  = 1,
        CUST_ROT1_YAW    = 0,
        SERVO1_REVERSED  = 0,
    },
    last_write_saved = nil,
    get = function(self, name)
        return self.params[name]
    end,
    set = function(self, name, val)
        if self.params[name] == nil then return false end
        self.params[name] = val
        self.last_write_saved = false
        return true
    end,
    set_and_save = function(self, name, val)
        if self.params[name] == nil then return false end
        self.params[name] = val
        self.last_write_saved = true
        return true
    end
}

function M.reset_state()
    M.sim_time_ms = 1000
    gcs.messages = {}
    CAN.dev1.rx_queue = {}
    CAN.dev1.tx_queue = {}
    CAN.dev2.rx_queue = {}
    CAN.dev2.tx_queue = {}
    SRV_Channels.outputs = {}
    SRV_Channels.fail_output = false
    arming._armed = false
    arming.arm_allowed = true
    arming.disarm_allowed = true
    vehicle._mode = 0
    vehicle.mode_change_allowed = true
    ahrs:set_state(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -9.81, true)
    baro:set_state(0.0, 101325.0, 20.0, true)
    param.params["RCMAP_PITCH"]      = 1
    param.params["RCMAP_ROLL"]       = 2
    param.params["RCMAP_THROTTLE"]   = 3
    param.params["RCMAP_YAW"]        = 4
    param.params["RCMAP_FORWARD"]    = 5
    param.params["RCMAP_LATERAL"]    = 6
    param.params["MOT_PWM_MIN"] = 1100
    param.params["MOT_PWM_MAX"] = 1900
    for m = 1, 6 do
        param.params["MOT_" .. m .. "_DIRECTION"] = 1
        param.params["SERVO" .. m .. "_FUNCTION"] = 32 + m
        param.params["SCR_USER" .. m] = 0
    end
    param.params["ATC_ANG_RLL_P"]    = 6.0
    param.params["ATC_RAT_RLL_P"]    = 0.135
    param.params["ATC_RAT_RLL_I"]    = 0.09
    param.params["ATC_RAT_RLL_D"]    = 0.0036
    param.params["ATC_RAT_RLL_IMAX"] = 0.444
    param.params["ATC_ANG_PIT_P"]    = 6.0
    param.params["ATC_RAT_PIT_P"]    = 0.135
    param.params["ATC_RAT_PIT_I"]    = 0.09
    param.params["ATC_RAT_PIT_D"]    = 0.0036
    param.params["ATC_RAT_PIT_IMAX"] = 0.444
    param.params["ATC_ANG_YAW_P"]    = 6.0
    param.params["ATC_RAT_YAW_P"]    = 0.18
    param.params["ATC_RAT_YAW_I"]    = 0.018
    param.params["ATC_RAT_YAW_D"]    = 0.0
    param.params["ATC_RAT_YAW_IMAX"] = 0.222
    param.params["PSC_D_POS_P"]      = 3.0
    param.params["PSC_D_VEL_P"]      = 8.0
    param.params["PSC_D_VEL_I"]      = 0.0
    param.params["PSC_D_VEL_D"]      = 0.0
    param.params["PSC_D_ACC_P"]      = 0.05
    param.params["PSC_D_ACC_I"]      = 0.01
    param.params["PSC_D_ACC_D"]      = 0.0
    param.params["MOT_SAFE_DISARM"]  = 0
    param.params["BARO_PROBE_EXT"]   = 768
    param.params["AHRS_ORIENTATION"] = 4
    param.params["FRAME_CONFIG"]     = 7
    param.params["CUST_ROT_ENABLE"]  = 1
    param.params["CUST_ROT1_YAW"]    = 0
    param.params["SERVO1_REVERSED"]  = 0
    param.last_write_saved = nil
    for _, ch in pairs(rc.channels) do
        ch.override_pwm = 0
    end
end

return M
