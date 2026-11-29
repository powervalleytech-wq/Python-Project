"""
DFRobot Industrial-Grade RS485 Temperature & Humidity Sensor reader for the
LattePanda 3 Delta with the RS485 Connector Expansion Shield (V1).

Product: https://www.dfrobot.com/product-2279.html

Wiring (sensor -> shield):
    A+  -> A
    B-  -> B
    V+  -> 12V   (the sensor needs 12 V; make sure the shield's 12V pin is powered)
    GND -> GND

DFR0779 RS485 shield: it is wired to the LattePanda's own UART and shows up as
COM4 on the LattePanda 3 Delta, so no Arduino is needed. Tested: sensor at
address 2, 9600 baud, read with:  python rs485_temp_humidity.py

Other shields that sit on the LattePanda's onboard Arduino (ATmega32U4, "LattePanda
Leonardo"), so the PC cannot reach the RS485 bus directly. Upload
rs485_bridge/rs485_bridge.ino to the Leonardo first (Arduino IDE: Board =
Arduino Leonardo), close the Arduino IDE, then run this script on the
Leonardo's port (e.g. COM3). The bridge follows the baud rate this script opens
the port with, so --baud sets the real RS485 speed.
If you use a USB-to-RS485 adapter instead, just point --port at the adapter.

Protocol: Modbus RTU, 8 data bits, no parity, 1 stop bit.
    Defaults: slave address 1, 9600 baud (SEN0438 manual). The address is set by
    an 8-way DIP switch inside the sensor (switch 1..8 = 1,2,4,...,128).
    Power: 12-36 V DC (the manual's wiring diagram shows a 15-36 V supply).
    Function 0x03 (read holding registers), 2 registers from 0x0000:
        register 0x0000 = humidity    x10, unsigned  (e.g. 658 -> 65.8 %RH)
        register 0x0001 = temperature x10, signed    (e.g. 0xFF9B -> -10.1 C)
    Request:  01 03 00 00 00 02 C4 0B
    Reply:    01 03 04 [hum hi][hum lo][temp hi][temp lo] [crc lo][crc hi]

Install:  pip install pyserial

Usage:
    python rs485_temp_humidity.py --list                   # show serial ports
    python rs485_temp_humidity.py --port COM3              # read once per second
    python rs485_temp_humidity.py --port COM3 --interval 5 --csv th_log.csv
    python rs485_temp_humidity.py --port COM3 --once
    python rs485_temp_humidity.py --port COM3 --check-bridge  # is the bridge sketch running?
    python rs485_temp_humidity.py --port COM3 --scan       # find address / baud
    python rs485_temp_humidity.py --port all --scan        # try every serial port
    python rs485_temp_humidity.py --port COM3 --diagnose   # show raw bytes
    python rs485_temp_humidity.py --selftest               # no hardware needed
"""

import argparse
import csv
import struct
import sys
import time
from datetime import datetime

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # allow --selftest without pyserial
    serial = None

DEFAULT_BAUD = 9600
DEFAULT_ADDRESS = 2  # this sensor's DIP switch setting (found with --scan)
DEFAULT_PORT = "COM4"  # DFR0779 RS485 shield on the LattePanda 3 Delta
REG_START = 0x0000      # humidity, then temperature
REG_COUNT = 2
FUNC_READ_HOLDING = 0x03
# 1200 is left out on purpose: opening a Leonardo port at 1200 baud resets it
# into the bootloader.
SCAN_BAUDS = (9600,)  # SEN0438 manual: 9600 baud, address set by an internal DIP switch
ALL_SCAN_BAUDS = (9600, 4800, 2400, 19200, 38400, 57600, 115200)


class ModbusError(Exception):
    pass


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_read_request(address: int, start: int, count: int) -> bytes:
    frame = struct.pack(">BBHH", address, FUNC_READ_HOLDING, start, count)
    return frame + struct.pack("<H", crc16_modbus(frame))


def parse_read_reply(reply: bytes, address: int, count: int) -> list:
    """Check a function-0x03 reply and return its register values."""
    if len(reply) >= 5 and reply[1] == FUNC_READ_HOLDING | 0x80:
        raise ModbusError(f"sensor returned Modbus exception code {reply[2]}")
    expected = 5 + 2 * count
    if len(reply) < expected:
        raise ModbusError(f"short reply ({len(reply)} of {expected} bytes): {reply.hex(' ')}")
    reply = reply[:expected]
    if struct.unpack("<H", reply[-2:])[0] != crc16_modbus(reply[:-2]):
        raise ModbusError(f"CRC mismatch: {reply.hex(' ')}")
    if reply[0] != address or reply[1] != FUNC_READ_HOLDING or reply[2] != 2 * count:
        raise ModbusError(f"unexpected reply header: {reply.hex(' ')}")
    return list(struct.unpack(f">{count}H", reply[3:3 + 2 * count]))


def decode(registers: list) -> tuple:
    """Return (temperature_C, humidity_%RH) from the two registers."""
    humidity = registers[0] / 10.0
    temp_raw = registers[1] - 0x10000 if registers[1] & 0x8000 else registers[1]
    return temp_raw / 10.0, humidity


class Sensor:
    def __init__(self, port: str, baud: int, address: int, timeout: float = 1.0,
                 verbose: bool = False, rts: bool = True):
        self.address = address
        self.timeout = timeout
        self.verbose = verbose
        self.last_reply = b""
        self.late_bytes = b""
        # RTS is set before opening: some RS485 boards use it as the
        # send/listen switch, and the wrong level blocks every reply.
        self.ser = serial.Serial(baudrate=baud, bytesize=8, parity="N", stopbits=1,
                                 timeout=0.05)
        self.ser.rts = rts
        self.ser.port = port
        self.ser.open()
        # The Leonardo bridge needs a moment after the port opens.
        time.sleep(0.5)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def read_registers(self, start: int = REG_START, count: int = REG_COUNT) -> list:
        request = build_read_request(self.address, start, count)
        late = self.ser.read(self.ser.in_waiting or 0)  # reply that came after the last timeout
        if late:
            self.late_bytes += late
            if self.verbose:
                print(f"  late RX: {late.hex(' ')}")
        self.ser.write(request)
        self.ser.flush()
        if self.verbose:
            print(f"  TX: {request.hex(' ')}")

        expected = 5 + 2 * count
        reply = b""
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            reply += self.ser.read(expected - len(reply))
            if len(reply) >= expected:
                break
            if len(reply) >= 5 and reply[1] & 0x80:  # exception reply is 5 bytes
                break
        self.last_reply = reply
        if self.verbose:
            print(f"  RX: {reply.hex(' ') if reply else '(nothing)'}")
        if not reply:
            raise ModbusError("no reply (check wiring, 12 V power, address and baud; try --scan)")
        return parse_read_reply(reply, self.address, count)

    def read(self) -> tuple:
        return decode(self.read_registers())


def list_ports():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("No serial ports found.")
    for p in ports:
        print(f"{p.device:15} {p.description}")


BRIDGE_CHECK_BAUD = 14400  # must match CHECK_BAUD in rs485_bridge.ino


def check_bridge(port: str) -> bool:
    """Ask the Leonardo bridge sketch to identify itself (does not touch RS485)."""
    print(f"Asking the bridge sketch on {port} to identify itself...")
    with serial.Serial(port, BRIDGE_CHECK_BAUD, timeout=0.1) as ser:
        ser.dtr = True
        time.sleep(0.5)
        ser.reset_input_buffer()
        ser.write(b"?")
        ser.flush()
        reply = b""
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and b"\n" not in reply:
            reply += ser.read(64)
    text = reply.decode("ascii", "replace").strip()
    if text.startswith("RS485-BRIDGE OK"):
        print(f"Bridge is running: {text}")
        print("  tx = bytes the bridge sent to the RS485 shield since power-up")
        print("  rx = bytes the bridge received back from the RS485 bus")
        print("If tx > 0 but rx = 0 after a --scan, the sensor never answered: "
              "check 12 V, A/B wiring and the shield's switches.")
        return True
    if text:
        print(f"Got an unexpected answer: {reply!r}")
    else:
        print("No answer. The bridge sketch is not running on this port: re-upload "
              "rs485_bridge/rs485_bridge.ino (Board: Arduino Leonardo, the Leonardo's "
              "port), and check with --list that this is the Leonardo's port.")
    return False


def tx_test(port: str, seconds: float = 10.0):
    """Drive the bus so a multimeter on A-B shows whether this port reaches the shield."""
    print("Put a multimeter (DC volts) on the shield's A (red probe) and B (black probe).")
    for rts in (True, False):
        print(f"\nIDLE for {seconds:.0f} s - note the voltage...")
        time.sleep(seconds)
        print(f"SENDING with RTS {'on' if rts else 'off'} for {seconds:.0f} s - note the voltage...")
        with serial.Serial(baudrate=9600, timeout=0) as ser:
            ser.rts = rts
            ser.port = port
            ser.open()
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                ser.write(b"\x00" * 96)  # mostly '0' bits: pulls A below B
                ser.flush()
    print("\nDone. If the voltage never changed between IDLE and SENDING, this port is "
          "not connected to the shield's RS485 transmitter.")


def scan(port: str, addresses, bauds=SCAN_BAUDS) -> bool:
    print("Scanning (Ctrl+C to stop)...")
    heard_anything = False
    for baud, rts in [(b, r) for b in bauds for r in (True, False)]:
        print(f"  {baud} baud, RTS {'on' if rts else 'off'} ...")
        try:
            sensor = Sensor(port, baud, DEFAULT_ADDRESS, timeout=0.3, rts=rts)
        except (serial.SerialException, OSError) as e:
            print(f"    cannot open {port}: {e}")
            return False
        try:
            for addr in addresses:
                sensor.address = addr
                try:
                    temp, hum = sensor.read()
                except ModbusError:
                    if sensor.late_bytes:
                        heard_anything = True
                        print(f"    late bytes: {sensor.late_bytes.hex(' ')}")
                        sensor.late_bytes = b""
                    if sensor.last_reply:
                        heard_anything = True
                        print(f"    address {addr}: got bytes but not a valid reply: "
                              f"{sensor.last_reply.hex(' ')}")
                    continue
                print(f"Found sensor: address {addr}, {baud} baud -> "
                      f"{temp:.1f} C, {hum:.1f} %RH")
                print(f"Run: python {sys.argv[0]} --port {port} --baud {baud} --address {addr}"
                      f"{'' if rts else ' --rts off'}")
                return True
        finally:
            sensor.close()
    if heard_anything:
        print("No valid reply, but bytes did come back (see above): the bus is alive. "
              "Try swapping A and B, and send these bytes for analysis.")
    else:
        print("Not a single byte came back. Check: the port is the RS485 board's "
              "(COM4 for the DFR0779 shield), 12 V at the sensor, and try swapping A and B.")
    return False


def selftest():
    req = build_read_request(1, 0, 2)
    assert req.hex() == "010300000002c40b", req.hex()
    # Example reply: 65.8 %RH, -10.1 C
    body = bytes.fromhex("0103040292ff9b")
    reply = body + struct.pack("<H", crc16_modbus(body))
    temp, hum = decode(parse_read_reply(reply, 1, 2))
    assert (temp, hum) == (-10.1, 65.8), (temp, hum)
    try:
        parse_read_reply(reply[:-1] + b"\x00", 1, 2)
        raise AssertionError("bad CRC not detected")
    except ModbusError:
        pass
    # Example reply printed in the SEN0438 manual: 47.1 %RH, 21.4 C
    manual = bytes.fromhex("01030401D700D6CA69")
    assert decode(parse_read_reply(manual, 1, 2)) == (21.4, 47.1)
    print("Self-test passed.")


def main():
    ap = argparse.ArgumentParser(description="Read the DFRobot RS485 temperature & humidity sensor")
    ap.add_argument("--port", default=DEFAULT_PORT, help=f"serial port (default {DEFAULT_PORT})")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"RS485 baud (default {DEFAULT_BAUD})")
    ap.add_argument("--address", type=int, default=DEFAULT_ADDRESS,
                    help=f"Modbus slave address (default {DEFAULT_ADDRESS})")
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between readings (default 1)")
    ap.add_argument("--once", action="store_true", help="take one reading and exit")
    ap.add_argument("--csv", help="also log readings to this CSV file")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--scan", action="store_true", help="search for the sensor's address and baud")
    ap.add_argument("--scan-max", type=int, default=247, help="highest address to try in --scan (default 247)")
    ap.add_argument("--scan-all-bauds", action="store_true", help="--scan also tries other baud rates (slow)")
    ap.add_argument("--check-bridge", action="store_true",
                    help="check that the Leonardo bridge sketch is running on --port")
    ap.add_argument("--rts", choices=("on", "off"), default="on",
                    help="RTS line level; some RS485 boards use it for direction (default on)")
    ap.add_argument("--tx-test", action="store_true",
                    help="drive the bus so you can see with a multimeter on A-B if --port reaches the shield")
    ap.add_argument("--diagnose", action="store_true", help="print raw bytes sent and received")
    ap.add_argument("--selftest", action="store_true", help="test the protocol code without hardware")
    args = ap.parse_args()

    if args.selftest:
        selftest()
        return
    if serial is None:
        sys.exit("pyserial is not installed: pip install pyserial")
    bauds = ALL_SCAN_BAUDS if args.scan_all_bauds else SCAN_BAUDS
    if args.scan and args.port.lower() == "all":
        ports = [p.device for p in serial.tools.list_ports.comports()]
        print(f"Scanning every serial port: {', '.join(ports) or 'none'}")
        for port in ports:
            print(f"=== {port} ===")
            if scan(port, range(1, args.scan_max + 1), bauds):
                return
        sys.exit(1)
    if args.list or not args.port:
        if not args.port:
            print("Give the port with --port. Available ports:")
        list_ports()
        return
    if args.tx_test:
        tx_test(args.port)
        return
    if args.check_bridge:
        sys.exit(0 if check_bridge(args.port) else 1)
    if args.scan:
        sys.exit(0 if scan(args.port, range(1, args.scan_max + 1), bauds) else 1)

    sensor = Sensor(args.port, args.baud, args.address, verbose=args.diagnose,
                    rts=args.rts == "on")
    csv_file = writer = None
    if args.csv:
        csv_file = open(args.csv, "a", newline="")
        writer = csv.writer(csv_file)
        if csv_file.tell() == 0:
            writer.writerow(["timestamp", "temperature_C", "humidity_%RH"])

    print(f"Reading {args.port}, address {args.address}, {args.baud} baud. Ctrl+C to stop.")
    try:
        while True:
            start = time.monotonic()
            stamp = datetime.now().isoformat(timespec="seconds")
            try:
                temp, hum = sensor.read()
                print(f"{stamp}  Temperature: {temp:6.1f} C   Humidity: {hum:5.1f} %RH")
                if writer:
                    writer.writerow([stamp, temp, hum])
                    csv_file.flush()
            except ModbusError as e:
                print(f"{stamp}  Read failed: {e}")
            if args.once:
                break
            time.sleep(max(0.0, args.interval - (time.monotonic() - start)))
    except KeyboardInterrupt:
        pass
    finally:
        sensor.close()
        if csv_file:
            csv_file.close()


if __name__ == "__main__":
    main()
