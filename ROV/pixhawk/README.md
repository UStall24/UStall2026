# Pixhawk 4 Integration & ArduSub CAN Bridge

This directory contains the translation layer, test bench, and configuration documentation for integrating the **Pixhawk 4** (running **ArduSub v4.7.2+**) with the UStall ROV topside control system over **CAN bus**.

---

## 1. System Architecture

```
+--------------------------------------------------------------+
| Topside PC (UStall GUI / Windows WPF)                        |
| Sends pilot stick inputs, motor test & configs via CAN       |
+------------------------------+-------------------------------+
                               | USB (Virtual COM)
+------------------------------v-------------------------------+
| Waveshare / USB-CAN Adapter (125 kbps)                       |
+------------------------------+-------------------------------+
                               | CAN_H / CAN_L (Tether)
+------------------------------v-------------------------------+
| Pixhawk 4: CAN Port 1 or CAN Port 2                          |
|   (CAN_P1_DRIVER=1, CAN_D1_PROTOCOL=10, CAN_P1_BITRATE=125k) |
|   (CAN_P2_DRIVER=2, CAN_D2_PROTOCOL=12, CAN_P2_BITRATE=125k) |
|   |                                                          |
|   v                                                          |
| Lua Script: /APM/scripts/can_bridge.lua (v1.12)              |
|   - Auto-detects active CAN port (CAN 1 or CAN 2)            |
|   - Zero-allocation high-frequency CAN parsing (100 Hz)      |
|   - Auto-detects ArduSub RCMAP parameters dynamically        |
|   - Manages Arming / Disarming / Flight Modes (MAN/STAB/ALT) |
|   - Ingests Jetson MS5837-02BA01 depth (ID 185) -> AP_Baro   |
|   - Direct motor bench test with immediate neutral cutoff    |
|   |                                                          |
|   v                                                          |
| ArduSub Flight Controller Core (MANUAL / STABILIZE / ALT)    |
|   - IMU (Gyros + Accelerometers) for auto-leveling (400 Hz)  |
|   - AP_Baro_Scripting (BARO_TYPE_WATER) fed by Jetson CAN    |
|   - AP_Motors6DOF Thruster Matrix Mixer                      |
|   |                                                          |
|   v                                                          |
| Pixhawk 4 I/O PWM OUT (MAIN 1..6)                            |
+------------------------------+-------------------------------+
                               | Servo PWM (1100..1900 us)
+------------------------------v-------------------------------+
| ESCs (Electronic Speed Controllers) -> 6x Thrusters          |
+------------------------------+-------------------------------+
```

---

## 2. Required Pixhawk / ArduSub Parameters

Set the following parameters using **QGroundControl** or **Mission Planner**:

### CAN & Scripting Configuration
* `SCR_ENABLE` = `1` (Enable Lua scripting engine)
* `SCR_HEAP_SIZE` = `102400` (Allocate 100 KB heap for Lua scripts)
* `CAN_P1_DRIVER` = `1` (Enable CAN Port 1)
* `CAN_D1_PROTOCOL` = `10` (Assign CAN Driver 1 to **Scripting**)
* `CAN_P1_BITRATE` = `125000` (125 kbps matching the UStall USB-CAN adapter)
* `CAN_P2_DRIVER` = `2` *(Optional: Assign CAN Port 2 to Driver 2 for tether backup)*
* `CAN_D2_PROTOCOL` = `12` *(Optional: Assign CAN Driver 2 to **Scripting2** - NOT 10)*
* `CAN_P2_BITRATE` = `125000` *(Optional: 125 kbps)*

### Safety & Arming Configuration (Bench Testing without RC/Sensors)
* `ARMING_SKIPCHK` = `1048062` (Skip pre-arm checks in ArduSub during bench test, or `-1` to skip all)
* `BRD_SAFETY_DEFLT` = `0` (Disables physical safety switch button on Pixhawk 4)
* `MOT_SAFE_DISARM` = `0` (Outputs neutral 1500 µs while disarmed so bidirectional ESCs such as Blue Robotics Basic ESC initialize at boot and respond immediately to arming/bench motor tests; `1` disables PWM while disarmed)
* `FLTMODE_CH` = `0` (Disables flight mode RC channel so overrides cannot accidentally change modes)
* `FS_THR_ENABLE` = `0` (Disables throttle/RC failsafe since no physical RC receiver is plugged in)
* `FS_GCS_ENABLE` = `0` and `FS_PILOT_INPUT` = `0` (Disabled in `default.params` for CAN-only operation without MAVLink GCS, since `can_bridge.lua` provides the 500 ms pilot watchdog and 2-missed-ping auto-surface failsafe)

### RC Overrides & Dynamic Channel Map
* `RC_OPTIONS` = `0` (Ensure Bit 5 [Ignore Overrides] is NOT set)
* `RC_OVERRIDE_TIME` = `3.0` (Failsafe timeout in seconds for RC overrides)
* `RCMAP_FORWARD` = `5` (Surge input)
* `RCMAP_LATERAL` = `6` (Sway input)
* `RCMAP_THROTTLE` = `3` (Heave input)
* `RCMAP_YAW` = `4` (Yaw input)
* `RCMAP_PITCH` = `1`, `RCMAP_ROLL` = `2` (ArduSub defaults; `can_bridge.lua` auto-detects all 6 `RCMAP_*` channels)
* `RC1_DZ`..`RC6_DZ` = `10` (Tight deadband since `can_bridge.lua` already applies a center deadband; keeps low-gain control and auto-surface heave responsive)

### Board Orientation & External Depth Sensor (Jetson MS5837-02BA01 -> CAN ID 185)
* `AHRS_ORIENTATION` = `4` (`ROTATION_YAW_180` — Pixhawk 4 mounting arrow points to the rear of the ROV when `FWD = M6`; automatically switched to `100` / `CUST_ROT1_YAW = ±60°` when rotating the forward reference to `M2` or `M4`)
* `CUST_ROT_ENABLE` = `1` (Enables `CUST_ROT1_*` parameters so 120° forward-reference rotation stays aligned with `STABILIZE` and `DEPTH_HOLD`)
* `BARO_PROBE_EXT` = `32768` (Bit 15 = `AP_Baro_Scripting` `BARO_TYPE_WATER` backend fed by `can_bridge.lua` via `baro:handle_external_water()`; use `33536` = `768 | 32768` to also keep Pixhawk I2C Keller/MS5837 probing)
* `BARO_SPEC_GRAV` = `1.0` (Freshwater / indoor tank; use `1.024` for saltwater)
* `BARO_PRIMARY` = `0` *(ArduSub auto-detects the first `BARO_TYPE_WATER` sensor at boot and saves `BARO_PRIMARY` to that slot automatically; verify `BARO*_DEVID` / `SCALED_PRESSURE2` in QGroundControl after first boot with the patched firmware + Jetson running)*

#### MS583702BA01-50 Jetson Wiring, Publisher & Operating Limits (Datasheet Rev A12)
* **Jetson I2C Wiring (`3.3 V` Native):** Because the `MS583702BA01-50` is wired to the **Jetson** in the lower enclosure, the Jetson's `3.3 V` I2C header directly matches the sensor's `VDD = 1.5–3.6 V` (typ `3.0 V`, abs max `4.0 V`) rating — **no 5 V regulator is needed** (do **not** connect it to a 5 V rail). Place a `100 nF` min (`470 nF` typ) ceramic decoupling capacitor right across `VDD` (Pin 2) and `GND` (Pin 1). Fixed I2C address `0x76` (`1110110x`), max `400 kHz` SCL. Pinout: `1 = GND`, `2 = VDD`, `3 = SCL`, `4 = SDA`.
* **Jetson CAN Publisher ([`jetson_ms5837_can.py`](jetson_ms5837_can.py)):** Reads the MS5837-02BA01 over I2C with CRC-4 verification and 2nd-order temperature compensation (datasheet Rev A12 p. 7–8, 13), and broadcasts standard 11-bit **CAN ID `185`** at `20 Hz` on `can0` (`125 kbps`). Because CAN is broadcast, **both Pixhawk (`can_bridge.lua`) and the Topside GUI Telemetry tab receive `ID 185` simultaneously**.
  ```bash
  sudo ip link set can0 up type can bitrate 125000
  python3 jetson_ms5837_can.py --i2c-bus 1 --can-channel can0 --rate-hz 20 --spec-grav 1.0
  ```
* **Soldering & Waterproofing:** Use low-temperature no-clean solder paste (`230–240 °C`); do **not** clean with solvents or touch the protective gel. Seal the metal lid groove with a `1.8 ± 0.05 mm` ID × `0.8 ± 0.03 mm` CS O-ring inside a `3.07 ± 0.03 mm` housing bore.
* **EMI Shielding (`02BA01` vs `02BA21`):** `MS583702BA01-50` is the **non-shielded** variant. TE Connectivity recommends mounting non-shielded units inside a **grounded metal housing** and routing I2C away from ESC/thruster power wires to avoid electric-field noise.
* **Depth Range & Pool Care:** Extended linear ADC range is `10–2000 mbar` (**~10 m max freshwater depth** at sea level; rated operating range `300–1200 mbar`; overpressure survival `10 bar`). The Telemetry tab flags a warning at `≥ 1900 mbar`. TE does not recommend continuous chlorinated swimming pool immersion — rinse with fresh water and dry daily after pool sessions.

> **Spare Pixhawk 4 Boards:** Use [`firmware/ustall_overlay.params`](firmware/ustall_overlay.params) instead of `firmware/default.params` when configuring a freshly calibrated spare Pixhawk 4 so you do not overwrite its board-specific IMU/compass calibration offsets.

---

## 3. Recompiling ArduSub with UStall Custom Thruster Layout

ArduSub supports custom thruster geometries by configuring `SUB_FRAME_CUSTOM` (frame type 7) in `libraries/AP_Motors/AP_Motors6DOF.cpp`.



### 3-Vertical Thruster Delta Formation (120°) + 3-Horizontal (Counter-Clockwise 1–6)
*(Described in the Control Strategy Paper, Section 1.5)*

Numbered **counter-clockwise 1–6** starting from Front-Left looking from above, with **Front (main camera)** at `M6`:
* **Vertical Thrusters (M1, M3, M5):** Arranged symmetrically at 120°:
  - **M1 (Front Left):** Roll RIGHT (`+0.866` roll), Pitch UP (`+0.5` pitch), heave UP (`+1.0` throttle)
  - **M3 (Rear Center):** Pitch DOWN (`-1.0` pitch), heave UP (`+1.0` throttle)
  - **M5 (Front Right):** Roll LEFT (`-0.866` roll), Pitch UP (`+0.5` pitch), heave UP (`+1.0` throttle)
* **Horizontal Thrusters (M2, M4, M6):** Arranged tangentially at 120° (decoupled Surge / Sway / Yaw):
  - **M2 (Rear Left):** Forward (`+1.0` forward), Yaw RIGHT (`+1.0` yaw), Lateral (`-0.5` lateral)
  - **M4 (Rear Right):** Forward (`+1.0` forward), Yaw LEFT (`-1.0` yaw), Lateral (`+0.5` lateral)
  - **M6 (Front Center):** Lateral RIGHT (`+1.0` lateral), Yaw RIGHT (`+1.0` yaw)

In `libraries/AP_Motors/AP_Motors6DOF.cpp` (forked repo: `https://github.com/UStall24/ardusub`):
```cpp
case SUB_FRAME_CUSTOM:
    // Format: add_motor_raw_6dof(motor_num, roll, pitch, yaw, throttle, forward, lateral, test_order);
    // Counter-clockwise 1..6 (1, 3, 5 = Vertical 120 deg Delta; 2, 4, 6 = Horizontal 120 deg)
    // Motor 1: Front-Left (Roll +, Pitch +0.5, Heave +)
    add_motor_raw_6dof(AP_MOTORS_MOT_1,  0.866f,  0.5f,  0.0f,  1.0f,  0.0f,  0.0f, 1);
    // Motor 2: Rear-Left (Forward +, Yaw +, Lateral -0.5)
    add_motor_raw_6dof(AP_MOTORS_MOT_2,  0.0f,    0.0f,  1.0f,  0.0f,  1.0f, -0.5f, 2);
    // Motor 3: Rear-Center (Roll 0, Pitch -1.0, Heave +)
    add_motor_raw_6dof(AP_MOTORS_MOT_3,  0.0f,   -1.0f,  0.0f,  1.0f,  0.0f,  0.0f, 3);
    // Motor 4: Rear-Right (Forward +, Yaw -, Lateral +0.5)
    add_motor_raw_6dof(AP_MOTORS_MOT_4,  0.0f,    0.0f, -1.0f,  0.0f,  1.0f,  0.5f, 4);
    // Motor 5: Front-Right (Roll -, Pitch +0.5, Heave +)
    add_motor_raw_6dof(AP_MOTORS_MOT_5, -0.866f,  0.5f,  0.0f,  1.0f,  0.0f,  0.0f, 5);
    // Motor 6: Front-Center / Lateral Strafe (Lateral +, Yaw +)
    add_motor_raw_6dof(AP_MOTORS_MOT_6,  0.0f,    0.0f,  1.0f,  0.0f,  0.0f,  1.0f, 6);
    break;
```

---

### Compilation & Flashing Steps:
1. Clone ArduSub (v4.7.2 tag or ArduPilot master):
   ```bash
   git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
   cd ardupilot
   git checkout Sub-4.7.2
   git submodule update --init --recursive
   ```
2. Modify `libraries/AP_Motors/AP_Motors6DOF.cpp` with your desired `case SUB_FRAME_CUSTOM:` block.
3. Apply the Lua External Water Barometer patch in [`firmware/ardusub_lua_baro_patch/PATCH_INSTRUCTIONS.md`](firmware/ardusub_lua_baro_patch/PATCH_INSTRUCTIONS.md) (`AP_Baro_Scripting` + `baro:handle_external_water` Lua binding) so `can_bridge.lua` can feed Jetson `ID 185` pressure/temperature into native ArduSub `ALT_HOLD` / EKF3.
4. Configure and compile for Pixhawk 4:
   ```bash
   ./waf configure --board Pixhawk4
   ./waf sub
   ```
4. Output file: `build/Pixhawk4/bin/ardusub.apj`
5. Connect Pixhawk 4 via USB, open **QGroundControl** or **Mission Planner**, navigate to Firmware Setup, select **Custom Firmware**, and flash `ardusub.apj`.
6. Set parameter `FRAME_CONFIG` = `7` (`SUB_FRAME_CUSTOM`).

---

## 4. File Location on Pixhawk SD Card

Place `can_bridge.lua` on the Pixhawk's micro-SD card at:
```
/APM/scripts/can_bridge.lua
```

Reboot the Pixhawk. Monitor the GCS (QGroundControl / Mission Planner) message window for:
```
ROV CAN bridge v1.12 loaded
CAN bridge: driver ready on CAN1 (buffer 25)
```

---

## 5. CAN ID Protocol Reference

All communication uses **11-bit standard CAN frames** at **125 kbps** between the topside PC (`UsbCANWrapper.cs` / `LCECommunicationHelper.cs`) and `can_bridge.lua`.

| Command | TX ID (GUI -> Pixhawk) | RX ID (Pixhawk -> GUI) | TX Payload | RX Payload | Description / ArduSub Action |
| :--- | :---: | :---: | :--- | :--- | :--- |
| **Health Ping (GUI Probe)** | `40` | `41` | Empty (`0 B`) or `[1]` | `[1, armed, mode]` | Connection handshake & probe initiated by GUI; returns live armed state (`0`/`1`) and active ArduSub mode (`0`/`2`/`19`). |
| **Health Ping (ROV Heartbeat)** | `40` (ACK) | `41` (Ping) | `[2]` | `[2, armed, mode]` | Sent by Pixhawk every `2 s` while armed with live armed/mode telemetry; GUI auto-replies `40` with `[2]`. After 2 missed pings, ROV auto-surfaces (`1550 µs` gentle heave in `STABILIZE`, speed-limit compensated). |
| **Arm Thrusters** | `60` | `61` | Empty (`0 B`) or `1 B`: `[mode]` | `[1, mode]` = OK, `[0, mode]` = Fail | Neutralizes RC channels, sets requested mode (`0`/`2`/`19`, or `STABILIZE` if empty & in `MANUAL`), arms via `arming:arm()` (respects `ARMING_SKIPCHK`), and reports the actual active mode. |
| **Disarm Thrusters** | `70` | `71` | Empty (`0 B`) | `[1]` = OK, `[0]` = Fail | Disarms vehicle and releases all RC overrides (`0 µs`). |
| **Drive (Manual)** | `90` | — | Empty (`0 B`) = Mode only; `6 B`: `[FB, LR, UD, Yaw, Pitch, Roll]` | *None* | Switches to `MANUAL` (mode `19`) for direct open-loop control; updates RC overrides when 6-byte payload is present and armed. |
| **Drive (Stabilize)** | `100` | — | Empty (`0 B`) = Mode only; `6 B`: `[FB, LR, UD, Yaw, Pitch, Roll]` | *None* | Switches to `STABILIZE` (mode `0`); updates RC overrides (`1100..1900 µs`) when 6-byte payload is present and armed. |
| **Drive (Depth Hold)** | `110` | — | Empty (`0 B`) = Mode only; `6 B`: `[FB, LR, UD, Yaw, Pitch, Roll]` | *None* | Switches to `ALT_HOLD` (mode `2`) for automatic depth + attitude hold; updates RC overrides when 6-byte payload is present and armed. |
| **Parameter (Get/Set)** | `120` | `121` | Chunked (2–4 frames): `[(seq<<4)\|chunk, name_bytes]` + Execute `[(seq<<4)\|3, name_len]` (Get) or `[(seq<<4)\|3, name_len, save_flag, float32_le]` (Set) | `6 B`: `[seq, status, float32_le]` | Unified generic Get/Set for **any** ArduSub parameter (up to 16-char ASCII name) via `param:get` / `param:set` / `param:set_and_save`. Used for Speed Limit (`MOT_PWM_MIN/MAX`), Motor Config (`MOT_1..6_DIRECTION`, `SERVO1..6_FUNCTION`, blocked while armed), Axis Gains (`SCR_USER1..6`), PIDs (`ATC_*`, `PSC_D_*`), and arbitrary parameters from the Pixhawk Setup tab. Automatically refreshes bridge caches on write. Status: `1`=OK, `0`=NotFound, `2`=InvalidValue, `3`=WriteFailed, `4`=DisarmRequired, `5`=Incomplete. |
| **Bench Motor Test** | `170` | `171` | `7 B`: `[M1..M6, dur_10ms]` | `[1]` = Done, `[0]` = Busy/Err | Temporarily switches to `MANUAL` (`19`), pulses selected motor PWM (respecting `SERVO1..6_FUNCTION` port mapping and `MOT_1..6_DIRECTION`) for `dur_10ms * 10 ms` (max `2000 ms`), then restores neutral (`1500 µs`) and prior arm/mode state. |
| **IMU Stream Config (Get/Set)** | `180` | `181` | Empty (`0 B`) = Get; `2 B`: `[rate_hz, mask]` (`0..25 Hz`, `mask` bits: `0`=Att, `1`=Gyro, `2`=Accel) | `2 B`: `[rate_hz, mask]` | Configures periodic AHRS IMU telemetry streaming (`0 Hz` disables streaming; paused automatically during bench motor tests). |
| **IMU Attitude Stream** | — | `182` | *None* | `7 B`: `[roll_i16, pitch_i16, yaw_i16, status_u8]` (LE) | Periodic AHRS Euler angles in `deg * 100` (`0.01°` resolution); `status_u8` bit `0` = `ahrs:healthy()`. |
| **IMU Gyro Stream** | — | `183` | *None* | `6 B`: `[gx_i16, gy_i16, gz_i16]` (LE) | Periodic AHRS angular rates in `deg/s * 100` (`0.01 °/s` resolution). |
| **IMU Accel Stream** | — | `184` | *None* | `6 B`: `[ax_i16, ay_i16, az_i16]` (LE) | Periodic AHRS linear acceleration in `m/s² * 100` (`0.01 m/s²` resolution). |
| **Baro / Depth Broadcast (Jetson -> CAN)** | `185` (Jetson TX) | `185` (Pixhawk & GUI RX) | `7 B`: `[depth_cm_i16, press_dmbar_u16, temp_cC_i16, status_u8]` (LE) | *Same broadcast frame* | Published by `jetson_ms5837_can.py` at `20 Hz` (`depth` in `cm` positive downward, `pressure` in `0.1 mbar`, `temp` in `0.01 °C`; `status_u8` bit `0` = healthy, bit `1` = near 2-bar limit `≥ 1900 mbar`). `can_bridge.lua` injects valid frames into `baro:handle_external_water(Pa, °C)` without resetting topside failsafe timers; GUI displays them directly in the Telemetry tab. |

* **Stick & Motor Byte Encoding:** `0` -> `1100 µs` (full reverse), `127`/`128` -> `1500 µs` (neutral with deadband), `255` -> `1900 µs` (full forward).

---

## 6. Topside GUI Operating Checklist

1. **Connect CAN Adapter:**
   * Plug in the USB-CAN adapter (`USB-SERIAL CH340`) and power on the ROV.
   * In **Pixhawk Quick Setup** (bottom-right of Camera View) or the **Pixhawk Setup** tab, click **Connect CAN**.
   * Verify the console logs `Connected to Pixhawk on COMx (DISARMED).` (or `ARMED (<MODE>)` if already armed).
2. **Connect Controller / Enable Input:**
   * Plug in the Xbox controller and click **Connect to Controller** (or enable **Keyboard** in the **Controller Settings** tab).
   * Ensure **Control Input** is set to `Active`.
3. **Select Flight Mode & Speed Limit:**
   * Choose the desired **Flight Mode**:
     * `STABILIZE` *(Default)*: Active IMU roll/pitch leveling and heading hold.
     * `DEPTH_HOLD`: Automatic depth hold (via external pressure sensor) + attitude hold.
     * `MANUAL`: Direct open-loop thruster control without sensor stabilization.
   * Adjust the **Speed Limit** slider (`0–100%`) to cap maximum thruster output for indoor tank testing or precision maneuvers.
4. **Arm & Drive:**
   * Click **Arm Thrusters** when the water around the ROV is clear.
   * Drive using the controller sticks. If CAN packets stop for `> 500 ms`, the onboard watchdog neutralizes all thrusters to `1500 µs`. If 2 consecutive health pings (`ID 41 [2]` every `2 s`) go unanswered by the topside PC (`ID 40 [2]`), the ROV switches to `STABILIZE` and gently surfaces (`1550 µs` upward throttle, capped by `MOT_PWM_MAX`) for up to `30 s` (or until communication returns).
   * Click **Disarm Thrusters** immediately after surfacing or before handling the ROV.
5. **Thruster Config & Bench Testing (Optional):**
   * Open the **Thruster Config** tab to pull/apply per-thruster directions (`MOT_1..6_DIRECTION`), ESC port mappings (`OUT1–OUT6`), and per-axis gains (`Forward/Lateral/Heave/Yaw/Pitch/Roll`), or enter a target PWM (`1100–1900 µs`, default `1560 µs`) and click **Test** on `M1`–`M6` to pulse individual thrusters for `1.5 s`.
6. **Live AHRS IMU & Depth Telemetry (Optional):**
   * Open the **Telemetry** tab to stream live Pixhawk AHRS **Attitude** (Roll/Pitch/Yaw), **Gyroscope** (X/Y/Z in `°/s`), **Accelerometer** (X/Y/Z + magnitude `|a|` in `m/s²` and `g`), and **MS5837-02BA Depth / Pressure / Water Temperature** (with health & near-2-bar-limit warning) at `5–25 Hz` (default `10 Hz`). Streaming starts automatically when the tab is opened and pauses when switching away to conserve CAN bandwidth.

---

## 7. Running the Automated Test Bench

An automated test bench is located in `ROV/pixhawk/test_bench/` to verify every CAN frame, RC override, motor test, mode switch, and failsafe without needing physical hardware connected.

### How to Run:

From the repository root, run the Python test harness (requires 64-bit Lua 5.5 DLL at `C:\Program Files\lua-5.5.0_Win64_bin\lua55.dll`):
```powershell
python ROV/pixhawk/test_bench/run_test_bench.py
```

Or run the standalone pure-Lua suite directly with a standard `lua` interpreter:
```powershell
lua ROV/pixhawk/test_bench/test_can_bridge.lua
```

### Test Bench Files:
* `test_bench/mock_ardupilot.lua`: Comprehensive mock of all ArduSub Lua runtime globals (`CAN`, `CANFrame`, `rc`, `SRV_Channels`, `arming`, `vehicle`, `ahrs`, `baro`, `gcs`, `millis`, `param`).
* `test_bench/test_can_bridge.lua`: Single-source-of-truth pure-Lua verification suite (35 end-to-end test cases covering protocol, safety, failsafes, motor tests, unified params, IMU, and MS5837-02BA depth streaming).
* `test_bench/run_test_bench.py`: Thin Python `ctypes` launcher that executes `test_can_bridge.lua` directly via `lua55.dll`.

### Verified Test Cases (35):
1. **Health Ping (ID 40 -> 41):** Connection probe and live `[1, armed, mode]` telemetry.
2. **Mode Switch with 0-Byte Drive Frame & Legacy ID Rejection:** Verifies 0-byte `ID 90/100/110` switches flight mode without overwriting RC overrides, and legacy IDs (`50`/`80`/`160`) are ignored.
3. **Arm Thrusters (ID 60 -> 61):** Arming into default `STABILIZE` mode and actual mode reporting.
4. **Pilot Drive Stabilize Mode (ID 100):** Correct RC overrides on channels 1..6 in `STABILIZE` (mode 0).
5. **Pilot Drive Depth Hold Mode (ID 110):** Mode transition to `ALT_HOLD` (mode 2) for depth + attitude hold.
6. **Pilot Drive Manual Mode (ID 90):** Mode transition to `MANUAL` (mode 19) for direct open-loop control.
7. **Watchdog Timeout Failsafe:** Pilot packet loss > 500 ms immediately neutralizes all thrusters to `1500 µs`.
8. **Auto-Surface on 2 Missed Health Pings & Recovery (ID 41/40 [2]):** Switches to `STABILIZE` and applies `1550 µs` upward throttle after 2 unanswered pings, cancelling immediately on link recovery without echoing.
9. **Disarm Thrusters (ID 70 -> 71):** Disarms vehicle and releases RC overrides back to autopilot (`0 µs`).
10. **Direct Motor Bench Test (ID 170 -> 171):** Isolated pulse in `MANUAL` mode (19), automatic neutral restoration, prior mode restore, and disarm return.
11. **Dual CAN Port Redundancy:** Automatic port switching and reply routing between CAN1 and CAN2.
12. **DroneCAN & RTR Filtering:** Rejection of 29-bit extended frames, RTRs, and error frames.
13. **Arm in Requested Mode & Global Speed Limit (ID 60 [mode], Unified Param 120 -> 121):** Verifies arming directly into `MANUAL`/`STABILIZE`/`ALT_HOLD`, `MOT_PWM_MIN/MAX` speed scaling, and `0%` neutral guard.
14. **Emergency Disarm Cancels Active Motor Test (ID 70):** Verifies disarming mid-test immediately neutralizes motor outputs and suppresses stale `ID 171` completion frames.
15. **Remapped ESC Port Motor Test Routing:** Verifies `SERVO2_FUNCTION = 33` routes M1 bench tests to `OUT2`.
16. **Motor Config Directions & ESC Port Mapping (Unified Param 120 -> 121):** Verifies live Get/Set of `MOT_1..6_DIRECTION` and `SERVO1..6_FUNCTION` plus armed write rejection (`DISARM_REQUIRED`).
17. **Per-Axis Gains Scaling & Persistence (Unified Param 120 -> 121):** Verifies per-axis RC gain scaling (`0–100%`) via `SCR_USER1..6`.
18. **Active CAN Port Isolation:** Verifies non-bridge traffic on CAN2 (DroneCAN extended frames or gripper `0x301`) does not hijack reply/heartbeat routing.
19. **Rapid Flight Mode Switching & Arm Guard During Motor Test:** Verifies immediate switching between `MANUAL`/`STABILIZE`/`ALT_HOLD` and rejection of `ID 60` while a bench motor test is active.
20. **Unified Generic Parameter Protocol & Validation (ID 120 -> 121):** Verifies chunked IEEE 754 float32 Get/Set round-trips for arbitrary 1–16 char ArduSub parameters (RAM vs Flash save, unknown param rejection).
21. **AHRS IMU Telemetry Streaming (ID 180 -> 181..184):** Verifies config Get/Set, `int16` little-endian Attitude/Gyro/Accel encoding + health bit, and clean disable.
22. **Safety Guards, Actual Arm Mode, Yaw Wrap & IMU Idle Pause:** Verifies actual mode reporting on `ID 61`, expanded armed param write guards, `[-180°, 180°]` yaw wrapping, 15 s IMU idle pause, motor test MANUAL-mode failure guard, and speed-limit-compensated auto-surface heave.
23. **Initial Load & GCS Greeting:** Validates boot sequence and CAN driver ready message.
24. **Watchdog Recovery on New Drive Frame:** Resumes control immediately when a new drive frame arrives after a 500 ms watchdog timeout.
25. **Long-Run Streaming Heap Stability:** Verifies negligible heap growth across 500 high-frequency streaming ticks.
26. **Mode Switch Retry on Sensor Delay:** Recovers gracefully via 1 s retry if a flight mode is initially rejected.
27. **Isolation of Active Bench Motor Test:** Prevents incoming drive frames from overriding channels or knocking the vehicle out of test mode.
28. **Dynamic RCMAP Auto-Detection:** Dynamically adapts to custom `RCMAP_*` channel assignments.
29. **Concurrent Motor Test Overlap Rejection:** Guards active bench test from overlapping `ID 170` commands.
30. **Heartbeat ACK Idle Keep-Alive & 30 s Max Auto-Surface Disarm:** Verifies `ID 40 [2]` replies prevent surfacing while idle, and verifies automatic disarm after `30 s` of surfacing.
31. **Motor Test Failure Recovery:** Verifies arm failure or `SRV_Channels` output error cleanly restores prior flight mode and disarms.
32. **External GCS Arm Timer Reset:** Verifies arming externally from GCS cleanly initializes watchdog and heartbeat timers.
33. **External GCS Disarm Cancels Active Motor Test:** Verifies external disarm mid-test neutralizes motor outputs, restores prior flight mode, and suppresses stale `ID 171`.
34. **Health Ping Masking & Mode Restore During Disarmed Motor Test:** Verifies `ID 40` health pings during a disarmed bench test report `armed = 0` and prior mode (preventing GUI `IsArmed` desync), and `ID 70` mid-test disarm restores the prior flight mode.
35. **Jetson MS5837-02BA External Water Baro Ingestion (RX ID 185):** Verifies valid `ID 185` frames inject pressure (Pa) and temperature (°C) into `baro:handle_external_water()`, rejects unhealthy/out-of-range/short frames, and proves onboard Jetson `ID 185` traffic on CAN2 never hijacks `active_can_dev` or resets topside tether failsafe timers.
