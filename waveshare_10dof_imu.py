"""
Waveshare 10-DOF ROS IMU (A) reader for the LattePanda 3 Delta.

Product: https://www.waveshare.com/10-dof-ros-imu-a.htm
Wiki:    https://www.waveshare.com/wiki/10_DOF_ROS_IMU_(A)

IMU cable: red = VCC (3.3-5 V), black = GND, yellow = the IMU's output (TX),
blue = the IMU's input (RX). Tested on hardware: the wiki's labels (yellow "RXD",
blue "TXD") name the pin each wire goes TO on the other board.
UART: 115200 baud, 8 data bits, no parity, 1 stop bit. Waveshare does not state
the logic level; treat the IMU's pins as 3.3 V and never drive them with more.

WARNING: do NOT wire the IMU to the LattePanda 3 Delta's 4-pin "RS232" header
(COM1). It uses RS-232 voltages (about 9 V measured on its TX pin), which can
damage the IMU and which the IMU cannot read.

Wiring option A: USB-to-UART adapter (CP2102 / CH340 / FT232, set to 3.3 V)
    IMU yellow (IMU output) -> adapter RX
    IMU blue   (IMU input)  <- adapter TX
    IMU black  (GND) -- adapter GND
    IMU red    (VCC) -- adapter 3.3 V or 5 V
    Shows up as COMx (Windows) or /dev/ttyUSB0 (Linux).

Wiring option B: the LattePanda's onboard Arduino (ATmega32U4, "LattePanda
Leonardo") as a bridge. Upload imu_bridge/imu_bridge.ino to it first.
    IMU yellow (IMU output) -> RXD1 (D0)
    IMU blue   (IMU input)  <- TXD1 (D1) through a divider: TXD1 -[1k]- blue -[2k]- GND
                        (TXD1 is 5 V; the divider brings it down to ~3.3 V)
    IMU black  (GND) -- GND
    IMU red    (VCC) -- 5 V
    Read it on the Leonardo's own port, e.g. COM3. The IMU-side baud rate is
    set in the sketch, so --baud has no effect through the bridge.

Analog input A6 at the same time as the IMU: upload imu_a6_bridge/imu_a6_bridge.ino
instead of imu_bridge.ino. Signal (0-5 V only) -> A6, the pin marked D4; share GND.
The readings then show up here as "A6" and in the CSV columns a6_raw and a6_volts.

Auto-detect probes every serial port for IMU packets, so --port is optional.
On Linux add your user to the "dialout" group once so you can open the port
without sudo:  sudo usermod -aG dialout $USER   (then log out and back in)

Install:  pip install pyserial

Usage:
    python waveshare_10dof_imu.py                     # probe for the IMU, 50 Hz
    python waveshare_10dof_imu.py --list              # show serial ports and exit
    python waveshare_10dof_imu.py --port COM3 --diagnose   # raw bytes, to debug wiring
    python waveshare_10dof_imu.py --port COM3 --rate 100
    python waveshare_10dof_imu.py --port /dev/ttyUSB0 --csv imu_log.csv
    python waveshare_10dof_imu.py --selftest          # check parser, no hardware

Serial protocol (115200 8N1), from Waveshare's IMU serial library:
    [0x49] [address] [length] [data body ...] [checksum] [0x4D]
    checksum = (address + length + sum(data body)) & 0xFF
    Commands sent to the module start with a preamble (wakes a sleeping module)
    and use address 0xFF (broadcast). Data body byte 0 is the command ID.
"""

import argparse
import csv
import math
import re
import struct
import sys
import time
from dataclasses import dataclass, field

import serial
import serial.tools.list_ports

BAUDRATE = 115200
PKT_BEGIN = 0x49
PKT_END = 0x4D
BROADCAST_ADDR = 0xFF
MAX_RX_BODY = 73
PREAMBLE = bytes(47) + b"\xff\x00\xff"

# Scale factors for the raw values in a 0x11 report
SCALE_ACCEL = 9.8 * 16 / 32768        # m/s^2, range +-16 g
SCALE_GYRO = 2000 / 32768             # deg/s, range +-2000
SCALE_MAG = 4950 / 32768              # uT
SCALE_TEMP = 0.01                     # degC
SCALE_PRESSURE = 2000 / 8388608       # hPa
SCALE_HEIGHT = 9000 / 8388608         # m
SCALE_QUAT = 1 / 32768
SCALE_ANGLE = 180 / 32768             # deg
SCALE_A6 = 5.0 / 1023                 # V, Arduino 10-bit ADC with its 5 V supply as reference

A6_LINE = re.compile(rb"A6=(\d{1,4})\r\n")  # sent between IMU packets by imu_a6_bridge.ino
A6_MAX_AGE = 1.0                      # s, older A6 values are not reported

# Subscription tag bits: which fields are included in a 0x11 report
TAG_ACCEL = 0x0001          # acceleration without gravity
TAG_ACCEL_GRAVITY = 0x0002  # acceleration with gravity
TAG_GYRO = 0x0004
TAG_MAG = 0x0008
TAG_TEMP_PRESS_ALT = 0x0010
TAG_QUATERNION = 0x0020
TAG_EULER = 0x0040
TAG_ALL = 0x007F


@dataclass
class ImuReading:
    timestamp_ms: int = 0
    accel: tuple = None          # (x, y, z) m/s^2, gravity removed
    accel_gravity: tuple = None  # (x, y, z) m/s^2, includes gravity
    gyro: tuple = None           # (x, y, z) deg/s
    mag: tuple = None            # (x, y, z) uT
    temperature: float = None    # degC
    pressure: float = None       # hPa
    altitude: float = None       # m
    quaternion: tuple = None     # (w, x, y, z)
    euler: tuple = None          # (roll, pitch, yaw) deg
    a6_raw: int = None           # Arduino pin A6, 0-1023 (imu_a6_bridge.ino only)
    host_time: float = field(default_factory=time.time)


def build_packet(body: bytes, address: int = BROADCAST_ADDR) -> bytes:
    """Wrap a command body in the module's frame format."""
    checksum = (address + len(body) + sum(body)) & 0xFF
    return PREAMBLE + bytes([PKT_BEGIN, address, len(body)]) + body + bytes([checksum, PKT_END])


class PacketParser:
    """Byte-stream state machine that yields complete data bodies."""

    def __init__(self):
        self._buf = bytearray()
        self._text = bytearray()  # recent bytes that are not part of a packet
        self._a6 = None
        self._a6_time = 0.0

    @property
    def a6_raw(self):
        """Latest A6 value, or None if none arrived recently."""
        return self._a6 if time.monotonic() - self._a6_time <= A6_MAX_AGE else None

    def _skip(self, count):
        """Drop bytes that are not part of a packet, picking out A6 lines."""
        self._text += self._buf[:count]
        del self._buf[:count]
        end = 0
        for m in A6_LINE.finditer(self._text):
            self._a6, self._a6_time, end = int(m[1]), time.monotonic(), m.end()
        del self._text[:max(end, len(self._text) - 16)]

    def feed(self, data: bytes):
        self._buf.extend(data)
        bodies = []
        while True:
            start = self._buf.find(PKT_BEGIN)
            if start < 0:
                self._skip(len(self._buf))
                break
            self._skip(start)
            if len(self._buf) < 3:
                break
            address, length = self._buf[1], self._buf[2]
            if address == BROADCAST_ADDR or length == 0 or length > MAX_RX_BODY:
                self._skip(1)  # not a real start code, resync
                continue
            total = length + 5
            if len(self._buf) < total:
                break
            body = bytes(self._buf[3:3 + length])
            checksum, end = self._buf[3 + length], self._buf[4 + length]
            if end == PKT_END and checksum == (address + length + sum(body)) & 0xFF:
                bodies.append(body)
                del self._buf[:total]
            else:
                self._skip(1)
        return bodies


def _s24(b: bytes) -> int:
    """Little-endian signed 24-bit integer."""
    value = b[0] | (b[1] << 8) | (b[2] << 16)
    return value - (1 << 24) if value & 0x800000 else value


def parse_report(body: bytes) -> ImuReading:
    """Decode a 0x11 (subscribed data) body into an ImuReading."""
    tag, timestamp = struct.unpack_from("<HI", body, 1)
    r = ImuReading(timestamp_ms=timestamp)
    pos = 7

    def vec(n, scale):
        nonlocal pos
        values = struct.unpack_from("<%dh" % n, body, pos)
        pos += 2 * n
        return tuple(v * scale for v in values)

    if tag & TAG_ACCEL:
        r.accel = vec(3, SCALE_ACCEL)
    if tag & TAG_ACCEL_GRAVITY:
        r.accel_gravity = vec(3, SCALE_ACCEL)
    if tag & TAG_GYRO:
        r.gyro = vec(3, SCALE_GYRO)
    if tag & TAG_MAG:
        r.mag = vec(3, SCALE_MAG)
    if tag & TAG_TEMP_PRESS_ALT:
        r.temperature = vec(1, SCALE_TEMP)[0]
        r.pressure = _s24(body[pos:pos + 3]) * SCALE_PRESSURE
        r.altitude = _s24(body[pos + 3:pos + 6]) * SCALE_HEIGHT
        pos += 6
    if tag & TAG_QUATERNION:
        r.quaternion = vec(4, SCALE_QUAT)
    if tag & TAG_EULER:
        r.euler = vec(3, SCALE_ANGLE)
    return r


class Waveshare10DofImu:
    def __init__(self, port: str, rate_hz: int = 50, use_compass: bool = False,
                 baudrate: int = BAUDRATE):
        self.ser = serial.Serial(port, baudrate, timeout=0.1)
        self.parser = PacketParser()
        self.rate_hz = max(0, min(250, rate_hz))
        self.use_compass = use_compass

    def send(self, body: bytes):
        self.ser.write(build_packet(body))
        self.ser.flush()
        time.sleep(0.05)

    def configure(self):
        """Same start-up sequence as Waveshare's ROS driver."""
        acc_still, still_to_zero, move_to_zero = 5, 255, 0
        barometer_filter, gyro_filter, acc_filter, compass_filter = 2, 1, 3, 5
        flags = ((barometer_filter & 3) << 1) | int(self.use_compass)
        self.send(bytes([0x12, acc_still, still_to_zero, move_to_zero, flags,
                         self.rate_hz, gyro_filter, acc_filter, compass_filter])
                  + struct.pack("<H", TAG_ALL))  # 0x12 set parameters
        self.send(b"\x03")  # wake up sensor
        self.send(b"\x19")  # enable automatic reporting
        self.send(b"\x05")  # zero the Z-axis (yaw) angle

    def readings(self, no_data_timeout: float = 3.0):
        """Generator yielding ImuReading objects as they arrive.

        Raises TimeoutError if no valid packet arrives for no_data_timeout seconds.
        """
        last_packet = time.monotonic()
        while True:
            data = self.ser.read(self.ser.in_waiting or 1)
            for body in self.parser.feed(data):
                last_packet = time.monotonic()
                if body[0] == 0x11 and len(body) >= 7:
                    reading = parse_report(body)
                    reading.a6_raw = self.parser.a6_raw
                    yield reading
            if time.monotonic() - last_packet > no_data_timeout:
                raise TimeoutError(f"no data from the IMU for {no_data_timeout:.0f} s")

    def close(self):
        try:
            self.send(b"\x18")  # stop automatic reporting
        finally:
            self.ser.close()


WIRING_CHECKLIST = """\
Check the 4-pin UART wiring:
  * IMU yellow (its output) -> RX, IMU blue (its input) <- TX (3.3 V level)
  * IMU black (GND) -> the same GND as the receiver (a common ground is required)
  * IMU red (VCC) -> 5 V or 3.3 V, and the IMU's LED is on
  * not the LattePanda's RS232 header (COM1): its RS-232 voltages do not work
  * the right port: run with --list, then pass --port"""


def list_ports():
    for p in serial.tools.list_ports.comports():
        print(f"{p.device:<16} {p.description}  [{p.hwid}]")


def probe_port(device: str, wait: float = 1.5) -> bool:
    """True if a valid IMU packet arrives on this port within `wait` seconds."""
    try:
        with serial.Serial(device, BAUDRATE, timeout=0.1) as ser:
            ser.reset_input_buffer()
            ser.write(build_packet(b"\x10"))  # ask for device status (read-only)
            parser = PacketParser()
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                if parser.feed(ser.read(ser.in_waiting or 1)):
                    return True
    except (serial.SerialException, OSError):
        pass
    return False


def diagnose(device: str, baudrate: int = BAUDRATE, seconds: float = 5.0):
    """Wake the IMU, ask for its status and hex-dump whatever comes back."""
    print(f"Listening on {device} at {baudrate} baud for {seconds:.0f} s ...")
    with serial.Serial(device, baudrate, timeout=0.1) as ser:
        ser.reset_input_buffer()
        for body in (b"\x03", b"\x10", b"\x19"):  # wake, status, auto-report on
            ser.write(build_packet(body))
            time.sleep(0.05)
        parser = PacketParser()
        total, packets = 0, 0
        received = bytearray()
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            data = ser.read(ser.in_waiting or 1)
            if data:
                total += len(data)
                received += data
                packets += len(parser.feed(data))
                if total <= 512:
                    print(data.hex(" "))
        ser.write(build_packet(b"\x18"))  # auto-report off again
    print(f"\nReceived {total} bytes, {packets} valid IMU packets.")
    received, a6_lines = A6_LINE.subn(b"", received)
    if a6_lines:
        print(f"Also received {a6_lines} readings of analog input A6.")
        # Judge the IMU's wiring on its own bytes only. A few leftover bytes are just
        # A6 lines cut off at the start or end of the listening time.
        total = len(received) if len(received) > 16 else 0
    if not packets and build_packet(b"\x03")[-8:] in received:
        print("These are the commands this program sent, coming straight back: the\n"
              "port's TX is wired to its own RX (loopback). The port works; connect the IMU.")
    elif packets:
        print(f"The IMU works on {device}. Run:  python waveshare_10dof_imu.py --port {device}")
    elif total and not received.strip(b"\x00"):
        print("Only 00 bytes: the receive line is not driven by a UART (floating wire or\n"
              "mains hum). Check the IMU's output (yellow) reaches RX and that GND is shared.")
    elif total:
        print("Bytes arrive but none form a valid packet: the baud rate or logic voltage is\n"
              "wrong, or the line is noisy. Try --baud 9600 / 57600 / 230400 / 460800\n"
              "(through the Arduino bridge, change Serial1.begin() in the sketch instead).")
    else:
        print("Nothing arrived on this port.\n" + WIRING_CHECKLIST)


def find_port():
    """Probe every serial port and return the one the IMU answers on.

    USB adapters are tried first, then the board's built-in UARTs (COMx, /dev/ttyS*).
    """
    ports = list(serial.tools.list_ports.comports())
    ports.sort(key=lambda p: "usb" not in p.hwid.lower())
    for p in ports:
        print(f"Probing {p.device} ({p.description}) ...")
        if probe_port(p.device):
            return p.device
    raise SystemExit("The IMU did not answer on any serial port ("
                     + (", ".join(p.device for p in ports) or "none found") + ").\n"
                     + WIRING_CHECKLIST)


def fmt(v, digits=2):
    return "  ".join(f"{x:8.{digits}f}" for x in v) if v else "-"


def selftest():
    """Round-trip a synthetic report through the parser, no hardware needed."""
    body = bytes([0x11]) + struct.pack("<HI", TAG_ALL, 1234)
    body += struct.pack("<3h", 0, 0, 0)
    body += struct.pack("<3h", 0, 0, round(9.8 / SCALE_ACCEL))
    body += struct.pack("<3h", round(10 / SCALE_GYRO), 0, 0)
    body += struct.pack("<3h", 100, -100, 50)
    body += struct.pack("<h", 2500)
    body += round(1013.25 / SCALE_PRESSURE).to_bytes(3, "little", signed=True)
    body += round(-12.5 / SCALE_HEIGHT).to_bytes(3, "little", signed=True)
    body += struct.pack("<4h", 32767, 0, 0, 0)
    body += struct.pack("<3h", round(45 / SCALE_ANGLE), 0, round(-90 / SCALE_ANGLE))
    frame = build_packet(body, address=0x00)[len(PREAMBLE):]
    parser = PacketParser()
    bodies = parser.feed(b"\x00\x49\x13garbage" + frame[:10]) + parser.feed(frame[10:])
    assert len(bodies) == 1, bodies
    r = parse_report(bodies[0])
    assert r.timestamp_ms == 1234
    assert math.isclose(r.accel_gravity[2], 9.8, abs_tol=0.01)
    assert math.isclose(r.gyro[0], 10, abs_tol=0.1)
    assert math.isclose(r.temperature, 25.0)
    assert math.isclose(r.pressure, 1013.25, abs_tol=0.01)
    assert math.isclose(r.altitude, -12.5, abs_tol=0.01)
    assert math.isclose(r.euler[0], 45, abs_tol=0.01) and math.isclose(r.euler[2], -90, abs_tol=0.01)
    assert parser.a6_raw is None
    # A6 lines between packets, one of them split across two reads
    assert len(parser.feed(frame + b"A6=512\r\n" + frame + b"A6=10")) == 2
    assert parser.a6_raw == 512
    assert len(parser.feed(b"23\r\n" + frame)) == 1 and parser.a6_raw == 1023
    print("selftest passed")


def main():
    ap = argparse.ArgumentParser(description="Read the Waveshare 10-DOF ROS IMU (A)")
    ap.add_argument("--port", help="serial port, e.g. COM1 or /dev/ttyS4 (default: probe all ports)")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--diagnose", action="store_true",
                    help="hex-dump raw bytes from --port to debug wiring")
    ap.add_argument("--baud", type=int, default=BAUDRATE, help=f"baud rate (default {BAUDRATE})")
    ap.add_argument("--rate", type=int, default=50, help="report rate in Hz, 1-250 (default 50)")
    ap.add_argument("--compass", action="store_true", help="fuse magnetometer into heading")
    ap.add_argument("--csv", help="also log every reading to this CSV file")
    ap.add_argument("--selftest", action="store_true", help="test the parser without hardware")
    args = ap.parse_args()

    if args.selftest:
        selftest()
        return
    if args.list:
        list_ports()
        return

    if args.diagnose:
        if not args.port:
            ap.error("--diagnose needs --port, e.g. --port COM1")
        diagnose(args.port, args.baud)
        return

    port = args.port or find_port()
    print(f"Opening {port} at {args.baud} baud ...")
    imu = Waveshare10DofImu(port, args.rate, args.compass, args.baud)
    imu.configure()

    writer = None
    log = open(args.csv, "w", newline="") if args.csv else None
    if log:
        writer = csv.writer(log)
        writer.writerow(["host_time", "imu_ms", "ax", "ay", "az", "gx", "gy", "gz",
                         "mx", "my", "mz", "temp_c", "pressure_hpa", "altitude_m",
                         "qw", "qx", "qy", "qz", "roll", "pitch", "yaw", "a6_raw", "a6_volts"])

    last_print = 0.0
    try:
        for r in imu.readings():
            if writer:
                writer.writerow([f"{r.host_time:.3f}", r.timestamp_ms,
                                 *(r.accel_gravity or [""] * 3), *(r.gyro or [""] * 3),
                                 *(r.mag or [""] * 3), r.temperature, r.pressure, r.altitude,
                                 *(r.quaternion or [""] * 4), *(r.euler or [""] * 3),
                                 *(("", "") if r.a6_raw is None else
                                   (r.a6_raw, f"{r.a6_raw * SCALE_A6:.4f}"))])
            if r.host_time - last_print >= 0.1:  # refresh the console at 10 Hz
                last_print = r.host_time
                print(f"t={r.timestamp_ms:>9} ms | "
                      f"Acc[m/s2] {fmt(r.accel_gravity)} | Gyro[deg/s] {fmt(r.gyro)} | "
                      f"Mag[uT] {fmt(r.mag, 1)} | "
                      f"RPY[deg] {fmt(r.euler)} | "
                      f"T/P/Alt {fmt((r.temperature, r.pressure, r.altitude)) if r.pressure is not None else '-'}"
                      + ("" if r.a6_raw is None else
                         f" | A6 {r.a6_raw:4d} {r.a6_raw * SCALE_A6:6.3f} V"))
    except KeyboardInterrupt:
        print("\nStopping.")
    except TimeoutError as e:
        print(f"\n{port}: {e}.\n{WIRING_CHECKLIST}", file=sys.stderr)
    finally:
        imu.close()
        if log:
            log.close()


if __name__ == "__main__":
    main()
