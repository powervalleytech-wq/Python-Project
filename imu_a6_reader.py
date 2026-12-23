"""
Read the Waveshare IMU and the Arduino's analog input A6 at the same time.

Uses waveshare_10dof_imu.py (unchanged, must be in the same folder) for the IMU part.
Upload imu_a6_bridge/imu_a6_bridge.ino to the LattePanda's Arduino first: it does the
same as imu_bridge.ino and also sends A6, 10 times a second.

Only one program can open the COM port, so run this script INSTEAD OF
waveshare_10dof_imu.py, not next to it.

Wiring: IMU as before. Signal (0-5 V only) -> A6, the pin marked D4; signal GND -> GND.

Install:  pip install pyserial

Usage:
    python imu_a6_reader.py --port COM3
    python imu_a6_reader.py --port COM3 --csv imu_a6_log.csv
    python imu_a6_reader.py --port COM3 --a6-only     # works without the IMU connected
"""

import argparse
import csv
import re
import sys
import time

import serial

import waveshare_10dof_imu as wimu

ADC_MAX = 1023      # 10-bit ADC
A6_MAX_AGE = 1.0    # s, an older A6 value is shown as missing
NO_DATA_TIMEOUT = 3.0
A6_LINE = re.compile(rb"A6=(\d{1,4})\r\n")
NO_A6 = ("No A6 readings on this port. Is imu_a6_bridge.ino uploaded "
         "(not imu_bridge.ino), and is this the Leonardo's port?")


class ImuA6Parser(wimu.PacketParser):
    """The IMU packet parser, also picking the A6 lines out of the same bytes."""

    def __init__(self):
        super().__init__()
        self._text = b""
        self._a6 = None
        self._a6_time = 0.0
        self.a6_count = 0

    @property
    def a6(self):
        """Latest raw A6 value (0-1023), or None if none arrived recently."""
        return self._a6 if time.monotonic() - self._a6_time <= A6_MAX_AGE else None

    def feed(self, data):
        text = self._text + data
        end = 0
        for m in A6_LINE.finditer(text):
            self._a6, self._a6_time, end = int(m[1]), time.monotonic(), m.end()
            self.a6_count += 1
        self._text = text[end:][-16:]  # may hold the start of the next line
        return super().feed(data)


def fmt_a6(raw, vref):
    return "A6 -" if raw is None else f"A6 {raw:4d} {raw * vref / ADC_MAX:6.3f} V"


def a6_cells(raw, vref):
    return ["", ""] if raw is None else [raw, f"{raw * vref / ADC_MAX:.4f}"]


def run_a6_only(port, vref, writer):
    if writer:
        writer.writerow(["host_time", "a6_raw", "a6_volts"])
    parser = ImuA6Parser()
    with serial.Serial(port, wimu.BAUDRATE, timeout=0.1) as ser:
        last, count = time.monotonic(), 0
        while True:
            parser.feed(ser.read(ser.in_waiting or 1))
            if parser.a6_count != count:
                last, count = time.monotonic(), parser.a6_count
                print(fmt_a6(parser.a6, vref))
                if writer:
                    writer.writerow([f"{time.time():.3f}", *a6_cells(parser.a6, vref)])
            elif time.monotonic() - last > NO_DATA_TIMEOUT:
                raise TimeoutError(NO_A6)


def run_imu_and_a6(port, rate, compass, vref, writer):
    if writer:
        writer.writerow(["host_time", "imu_ms", "ax", "ay", "az", "gx", "gy", "gz",
                         "mx", "my", "mz", "temp_c", "pressure_hpa", "altitude_m",
                         "qw", "qx", "qy", "qz", "roll", "pitch", "yaw",
                         "a6_raw", "a6_volts"])
    imu = wimu.Waveshare10DofImu(port, rate, compass)
    imu.parser = ImuA6Parser()
    start, last_print, warned = time.monotonic(), 0.0, False
    try:
        imu.configure()
        for r in imu.readings(NO_DATA_TIMEOUT):
            raw = imu.parser.a6
            if writer:
                writer.writerow([f"{r.host_time:.3f}", r.timestamp_ms,
                                 *(r.accel_gravity or [""] * 3), *(r.gyro or [""] * 3),
                                 *(r.mag or [""] * 3), r.temperature, r.pressure, r.altitude,
                                 *(r.quaternion or [""] * 4), *(r.euler or [""] * 3),
                                 *a6_cells(raw, vref)])
            if not warned and not imu.parser.a6_count and time.monotonic() - start > NO_DATA_TIMEOUT:
                warned = True
                print(NO_A6, file=sys.stderr)
            if r.host_time - last_print >= 0.1:  # refresh the console at 10 Hz
                last_print = r.host_time
                print(f"t={r.timestamp_ms:>9} ms | {fmt_a6(raw, vref)} | "
                      f"Acc[m/s2] {wimu.fmt(r.accel_gravity)} | "
                      f"Gyro[deg/s] {wimu.fmt(r.gyro)} | RPY[deg] {wimu.fmt(r.euler)}")
    except TimeoutError as e:
        hint = ("\nA6 is arriving, so the port and sketch are fine; the IMU is not answering."
                if imu.parser.a6_count else "")
        raise TimeoutError(f"{e}.{hint}\n{wimu.WIRING_CHECKLIST}") from None
    finally:
        imu.close()


def main():
    ap = argparse.ArgumentParser(description="Read the Waveshare IMU and Arduino pin A6 together")
    ap.add_argument("--port", default="COM3", help="the Leonardo's serial port (default COM3)")
    ap.add_argument("--rate", type=int, default=50, help="IMU rate in Hz, 1-250 (default 50)")
    ap.add_argument("--compass", action="store_true", help="fuse magnetometer into heading")
    ap.add_argument("--vref", type=float, default=5.0,
                    help="the board's measured 5 V supply, for accurate volts (default 5.0)")
    ap.add_argument("--csv", help="also log every reading to this CSV file")
    ap.add_argument("--a6-only", action="store_true", help="read only A6, without the IMU")
    args = ap.parse_args()

    log = open(args.csv, "w", newline="") if args.csv else None
    writer = csv.writer(log) if log else None
    try:
        if args.a6_only:
            run_a6_only(args.port, args.vref, writer)
        else:
            run_imu_and_a6(args.port, args.rate, args.compass, args.vref, writer)
    except KeyboardInterrupt:
        print("\nStopping.")
    except OSError as e:  # includes SerialException and TimeoutError
        sys.exit(f"{args.port}: {e}")
    finally:
        if log:
            log.close()


if __name__ == "__main__":
    main()
