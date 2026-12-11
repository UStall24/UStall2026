#!/usr/bin/env python3
"""
Jetson MS5837-02BA01 I2C-to-CAN Depth & Pressure Publisher
Project: UStall ROV 2026

Reads the TE Connectivity MS5837-02BA01 (2-bar) pressure & temperature sensor
connected to the Jetson's 3.3 V I2C bus (address 0x76) and broadcasts standard
11-bit CAN ID 185 (7 bytes LE) at 125 kbps to both:
  - Pixhawk 4 (`can_bridge.lua` -> `baro:handle_external_water()` -> EKF3 / ALT_HOLD)
  - Topside PC (`UStallGUI` Telemetry tab)

CAN ID 185 payload (7 bytes, little-endian):
  Bytes 0..1: depth_cm_i16    (int16,  depth in cm, positive downward)
  Bytes 2..3: press_dmbar_u16 (uint16, absolute pressure in 0.1 mbar)
  Bytes 4..5: temp_cC_i16     (int16,  water temperature in 0.01 deg C)
  Byte  6:    status_u8       (bit 0 = healthy, bit 1 = near 2-bar limit >= 1900 mbar)

Dependencies on Jetson:
  pip install smbus2 python-can
  sudo ip link set can0 up type can bitrate 125000
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
import time
from typing import Optional, Tuple

MS5837_ADDR = 0x76
CMD_RESET = 0x1E
CMD_ADC_READ = 0x00
CMD_PROM_READ_BASE = 0xA0
CMD_CONVERT_D1_4096 = 0x48
CMD_CONVERT_D2_4096 = 0x58

CONVERSION_WAIT_S = 0.010  # Datasheet Rev A12 p.2: OSR=4096 max conversion time is 8.61 ms
CAN_ID_BARO_DEPTH = 185
NEAR_MAX_MBAR = 1900.0     # MS5837-02BA extended linear ADC range ceiling is 2000 mbar (~10 m)
GRAVITY_M_S2 = 9.80665


def crc4_ms5837(prom_words: list[int]) -> int:
    """4-bit CRC per MS5837-02BA Datasheet Rev A12 p.13."""
    n_prom = list(prom_words[:7]) + [0]
    n_prom[0] &= 0x0FFF
    n_prom[7] = 0
    n_rem = 0
    for cnt in range(16):
        if cnt % 2 == 1:
            n_rem ^= n_prom[cnt >> 1] & 0x00FF
        else:
            n_rem ^= (n_prom[cnt >> 1] >> 8) & 0x00FF
        for _ in range(8):
            if n_rem & 0x8000:
                n_rem = ((n_rem << 1) ^ 0x3000) & 0xFFFF
            else:
                n_rem = (n_rem << 1) & 0xFFFF
    return (n_rem >> 12) & 0x000F


def compensate_ms5837_02ba(c: list[int], d1: int, d2: int) -> Tuple[float, float]:
    """
    1st + 2nd order compensation per MS5837-02BA Datasheet Rev A12 p.7-8.
    Returns (pressure_mbar, temperature_c).
    """
    d_t = d2 - (c[5] * 256)
    temp = 2000 + int((d_t * c[6]) / 8388608)

    off = (c[2] * 131072) + int((c[4] * d_t) / 64)
    sens = (c[1] * 65536) + int((c[3] * d_t) / 128)

    if temp < 2000:
        dt_low = temp - 2000
        ti = int((11 * d_t * d_t) / 34359738368)
        off_i = int((31 * dt_low * dt_low) / 8)
        sens_i = int((63 * dt_low * dt_low) / 32)
    else:
        ti = 0
        off_i = 0
        sens_i = 0

    off2 = off - off_i
    sens2 = sens - sens_i
    temp2_c = (temp - ti) / 100.0
    p2_mbar = int((int((d1 * sens2) / 2097152) - off2) / 32768) / 100.0
    return p2_mbar, temp2_c


def pack_can_185(depth_m: float, pressure_mbar: float, temp_c: float, healthy: bool) -> bytes:
    """Pack CAN ID 185 7-byte little-endian payload matching can_bridge.lua & UsbCANWrapper.cs."""
    depth_cm = max(-32768, min(32767, int(round(depth_m * 100.0))))
    press_dmbar = max(0, min(65535, int(round(pressure_mbar * 10.0))))
    temp_cc = max(-32768, min(32767, int(round(temp_c * 100.0))))
    near_max = pressure_mbar >= NEAR_MAX_MBAR
    status = (1 if healthy else 0) | (2 if near_max else 0)
    return struct.pack("<hHhB", depth_cm, press_dmbar, temp_cc, status)


class MS5837_02BA:
    def __init__(self, i2c_bus: int = 1, address: int = MS5837_ADDR) -> None:
        from smbus2 import SMBus  # Imported lazily so --self-test/--sim work without smbus2

        self._bus = SMBus(i2c_bus)
        self._addr = address
        self.c: list[int] = [0] * 7

    def init(self) -> None:
        self._bus.write_byte(self._addr, CMD_RESET)
        time.sleep(0.01)
        for i in range(7):
            data = self._bus.read_i2c_block_data(self._addr, CMD_PROM_READ_BASE + i * 2, 2)
            self.c[i] = (data[0] << 8) | data[1]

        crc_read = (self.c[0] >> 12) & 0x0F
        crc_calc = crc4_ms5837(self.c)
        if crc_read != crc_calc:
            raise RuntimeError(f"MS5837 PROM CRC mismatch: read=0x{crc_read:X}, calc=0x{crc_calc:X}")

        version = (self.c[0] >> 5) & 0x7F
        print(
            f"[MS5837] PROM OK (version=0x{version:02X}, C1={self.c[1]}, C2={self.c[2]}, "
            f"C3={self.c[3]}, C4={self.c[4]}, C5={self.c[5]}, C6={self.c[6]})"
        )

    def _read_adc(self, convert_cmd: int) -> int:
        self._bus.write_byte(self._addr, convert_cmd)
        time.sleep(CONVERSION_WAIT_S)
        data = self._bus.read_i2c_block_data(self._addr, CMD_ADC_READ, 3)
        return (data[0] << 16) | (data[1] << 8) | data[2]

    def read(self) -> Tuple[float, float]:
        d1 = self._read_adc(CMD_CONVERT_D1_4096)
        d2 = self._read_adc(CMD_CONVERT_D2_4096)
        if d1 == 0 or d2 == 0:
            raise RuntimeError(f"MS5837 ADC returned zero (D1={d1}, D2={d2})")
        return compensate_ms5837_02ba(self.c, d1, d2)

    def close(self) -> None:
        self._bus.close()


def run_self_test() -> int:
    # Datasheet Rev A12 p.7 worked example
    c_example = [0, 46372, 43981, 29059, 27842, 31553, 28165]
    p_mbar, temp_c = compensate_ms5837_02ba(c_example, 6465444, 8077636)
    assert abs(p_mbar - 1100.02) < 0.02, f"Expected ~1100.02 mbar, got {p_mbar}"
    assert abs(temp_c - 20.00) < 0.02, f"Expected ~20.00 C, got {temp_c}"

    # Verify low-temperature 2nd-order path (< 20 C)
    p_cold, t_cold = compensate_ms5837_02ba(c_example, 6465444, 7000000)
    assert t_cold < 20.0 and p_cold > 0.0

    # Verify CAN ID 185 packing
    payload = pack_can_185(2.45, 1253.6, 18.75, True)
    assert len(payload) == 7
    depth_cm, press_dmbar, temp_cc, status = struct.unpack("<hHhB", payload)
    assert (depth_cm, press_dmbar, temp_cc, status) == (245, 12536, 1875, 1)

    payload_warn = pack_can_185(9.20, 1915.2, 15.20, True)
    assert struct.unpack("<hHhB", payload_warn)[3] == 3

    print("[SELF-TEST] PASS: MS5837-02BA01 datasheet math & CAN ID 185 encoding verified.")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="MS5837-02BA01 Jetson I2C -> CAN ID 185 publisher")
    parser.add_argument("--i2c-bus", type=int, default=1, help="Jetson I2C bus index (default: 1)")
    parser.add_argument("--can-channel", default="can0", help="SocketCAN interface (default: can0)")
    parser.add_argument("--rate-hz", type=float, default=20.0, help="Publish rate in Hz (default: 20)")
    parser.add_argument("--spec-grav", type=float, default=1.0, help="Water specific gravity (1.0 fresh, 1.024 salt)")
    parser.add_argument("--surface-mbar", type=float, default=0.0, help="Fixed surface pressure mbar (0 = auto-zero at boot)")
    parser.add_argument("--sim", action="store_true", help="Simulate sensor readings without I2C/CAN hardware")
    parser.add_argument("--self-test", action="store_true", help="Run offline datasheet math & CAN packing self-test")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()

    can_bus = None
    can_mod = None
    sensor: Optional[MS5837_02BA] = None

    if not args.sim:
        import can as can_mod

        sensor = MS5837_02BA(i2c_bus=args.i2c_bus)
        for attempt in range(1, 6):
            try:
                sensor.init()
                break
            except Exception as exc:
                print(f"[MS5837] Init attempt {attempt}/5 failed: {exc}", file=sys.stderr)
                if attempt == 5:
                    raise
                time.sleep(0.5)

        can_bus = can_mod.interface.Bus(channel=args.can_channel, interface="socketcan")
        print(f"[CAN] Publishing MS5837-02BA01 on {args.can_channel} ID {CAN_ID_BARO_DEPTH} at {args.rate_hz:.1f} Hz")
    else:
        print(f"[SIM] Simulating MS5837-02BA01 at {args.rate_hz:.1f} Hz (Ctrl+C to stop)")

    # Auto-zero surface pressure from initial 5 valid samples if --surface-mbar == 0
    surface_mbar = args.surface_mbar
    if surface_mbar <= 0.0:
        if sensor is not None:
            samples: list[float] = []
            for _ in range(10):
                try:
                    p_mbar, _ = sensor.read()
                    if 850.0 <= p_mbar <= 1150.0:
                        samples.append(p_mbar)
                        if len(samples) >= 5:
                            break
                except Exception as exc:
                    print(f"[MS5837] Auto-zero sample error: {exc}", file=sys.stderr)
                time.sleep(0.05)
            if samples:
                surface_mbar = sum(samples) / len(samples)
            else:
                surface_mbar = 1013.25
                print("[MS5837] Warning: auto-zero failed or sensor submerged; defaulting to 1013.25 mbar", file=sys.stderr)
        else:
            surface_mbar = 1013.25
        print(f"[MS5837] Surface reference pressure: {surface_mbar:.2f} mbar")

    period_s = 1.0 / max(1.0, args.rate_hz)
    t0 = time.monotonic()
    last_can_err_t = -10.0

    try:
        while True:
            tick_start = time.monotonic()
            healthy = True
            try:
                if sensor is not None:
                    pressure_mbar, temp_c = sensor.read()
                else:
                    elapsed = tick_start - t0
                    depth_sim = 1.5 + 0.5 * math.sin(elapsed)
                    pressure_mbar = surface_mbar + (depth_sim * GRAVITY_M_S2 * args.spec_grav) / 0.1
                    temp_c = 19.5
                depth_m = ((pressure_mbar - surface_mbar) * 100.0) / (1000.0 * args.spec_grav * GRAVITY_M_S2)
            except Exception as exc:
                print(f"[MS5837] Read error: {exc}", file=sys.stderr)
                healthy = False
                pressure_mbar, temp_c, depth_m = 0.0, 0.0, 0.0

            payload = pack_can_185(depth_m, pressure_mbar, temp_c, healthy)

            if can_bus is not None and can_mod is not None:
                try:
                    msg = can_mod.Message(arbitration_id=CAN_ID_BARO_DEPTH, data=payload, is_extended_id=False)
                    can_bus.send(msg)
                except Exception as exc:
                    if tick_start - last_can_err_t >= 2.0:
                        last_can_err_t = tick_start
                        print(f"[CAN] Send error (will retry): {exc}", file=sys.stderr)
            else:
                print(
                    f"[SIM] ID={CAN_ID_BARO_DEPTH} depth={depth_m:+.2f}m "
                    f"press={pressure_mbar:.1f}mbar temp={temp_c:.2f}C ok={healthy}"
                )

            sleep_s = period_s - (time.monotonic() - tick_start)
            if sleep_s > 0:
                time.sleep(sleep_s)
    except KeyboardInterrupt:
        return 0
    finally:
        if sensor is not None:
            sensor.close()
        if can_bus is not None:
            can_bus.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
