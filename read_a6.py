"""
Read analog input A6 of the LattePanda 3 Delta's onboard Arduino from Python.

No custom Arduino code: the Arduino runs the ready-made StandardFirmata sketch,
which lets a PC program control its pins, and this script does the rest.

IMPORTANT: the Arduino holds one sketch at a time. While StandardFirmata is loaded,
imu_bridge.ino is not, so the IMU cannot be read through the Arduino. Upload
imu_bridge.ino again to go back to the IMU.

BEFORE uploading StandardFirmata, disconnect the IMU's yellow wire from RXD1 (D0):
Firmata can make unused digital pins outputs, which would drive against the IMU's output.

Setup (once):
    1) Arduino IDE: File -> Examples -> Firmata -> StandardFirmata
       (missing? install "Firmata" from Tools -> Manage Libraries)
    2) Tools -> Board -> Arduino Leonardo, choose its port, Upload, close the IDE
    3) pip install pyserial

Wiring: signal -> A6, which is the pin marked D4 on a Leonardo; signal GND -> GND.
    0-5 V only. Put about 1 kohm in series with the signal: Firmata may briefly
    drive this pin while it starts.

Usage:
    python read_a6.py --port COM3
    python read_a6.py --port COM3 --rate 50 --csv a6_log.csv
    python read_a6.py --port COM3 --once
"""

import argparse
import csv
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is not installed: pip install pyserial")

CHANNEL = 6        # A6
ADC_MAX = 1023     # 10-bit ADC

# Firmata protocol bytes
ANALOG_MESSAGE = 0xE0
REPORT_ANALOG = 0xC0
SET_PIN_MODE = 0xF4
MODE_ANALOG = 0x02
SYSEX_START, SYSEX_END = 0xF0, 0xF7
ANALOG_MAPPING_QUERY, ANALOG_MAPPING_RESPONSE = 0x69, 0x6A
SAMPLING_INTERVAL = 0x7A


class FirmataParser:
    """Turn the incoming byte stream into ("analog", channel, value) / ("sysex", data)."""

    def __init__(self):
        self._msg = bytearray()

    def feed(self, data):
        events = []
        for b in data:
            if b == SYSEX_END:
                if self._msg and self._msg[0] == SYSEX_START:
                    events.append(("sysex", bytes(self._msg[1:])))
                self._msg.clear()
            elif b & 0x80:  # every other message starts with a byte >= 0x80
                self._msg = bytearray([b])
            elif self._msg:
                self._msg.append(b)
                if self._msg[0] & 0xF0 == ANALOG_MESSAGE and len(self._msg) == 3:
                    events.append(("analog", self._msg[0] & 0x0F,
                                   self._msg[1] | (self._msg[2] << 7)))
                    self._msg.clear()
        return events


class FirmataAnalogInput:
    def __init__(self, port, channel=CHANNEL, rate_hz=10.0):
        self.channel = channel
        self.parser = FirmataParser()
        self.ser = serial.Serial(port, 57600, timeout=0.1, write_timeout=2)
        try:
            pin = self._find_pin()
            interval_ms = max(1, min(16383, round(1000 / rate_hz)))
            self.ser.write(bytes([SYSEX_START, SAMPLING_INTERVAL, interval_ms & 0x7F,
                                  interval_ms >> 7, SYSEX_END,
                                  SET_PIN_MODE, pin, MODE_ANALOG,
                                  REPORT_ANALOG | channel, 1]))
        except BaseException:
            self.ser.close()
            raise

    def _events(self):
        return self.parser.feed(self.ser.read(self.ser.in_waiting or 1))

    def _find_pin(self, timeout=8.0):
        """Ask Firmata which pin number carries our analog channel."""
        deadline = time.monotonic() + timeout
        next_query = 0.0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_query:  # repeat: the sketch may still be starting
                self.ser.write(bytes([SYSEX_START, ANALOG_MAPPING_QUERY, SYSEX_END]))
                next_query = time.monotonic() + 1.0
            for event in self._events():
                if event[0] == "sysex" and event[1][:1] == bytes([ANALOG_MAPPING_RESPONSE]):
                    pin = event[1][1:].find(self.channel)
                    if pin < 0:
                        raise RuntimeError(f"this board has no analog input A{self.channel}; "
                                           "was the sketch uploaded for Arduino Leonardo?")
                    return pin
        raise TimeoutError("no answer from Firmata. Is StandardFirmata uploaded (not "
                           "imu_bridge.ino), and is this the Leonardo's port?")

    def readings(self, no_data_timeout=3.0):
        """Yield raw values, 0-1023."""
        last = time.monotonic()
        while True:
            for event in self._events():
                if event[0] == "analog" and event[1] == self.channel:
                    last = time.monotonic()
                    yield event[2]
            if time.monotonic() - last > no_data_timeout:
                raise TimeoutError("Firmata stopped sending readings")

    def close(self):
        try:
            self.ser.write(bytes([REPORT_ANALOG | self.channel, 0]))
        except serial.SerialException:
            pass
        finally:
            self.ser.close()


def main():
    ap = argparse.ArgumentParser(description="Read Arduino analog input A6 through StandardFirmata")
    ap.add_argument("--port", default="COM3", help="the Leonardo's serial port (default COM3)")
    ap.add_argument("--rate", type=float, default=10.0, help="readings per second, 0.1-100 (default 10)")
    ap.add_argument("--vref", type=float, default=5.0,
                    help="the board's measured 5 V supply, for accurate volts (default 5.0)")
    ap.add_argument("--csv", help="also log every reading to this CSV file")
    ap.add_argument("--once", action="store_true", help="read one value and exit")
    args = ap.parse_args()
    if not 0.1 <= args.rate <= 100:
        ap.error("--rate must be between 0.1 and 100")

    adc = log = None
    try:
        print(f"Connecting to Firmata on {args.port} ...")
        adc = FirmataAnalogInput(args.port, CHANNEL, args.rate)
        writer = None
        if args.csv:
            log = open(args.csv, "w", newline="")
            writer = csv.writer(log)
            writer.writerow(["host_time", "a6_raw", "a6_volts"])
        # A slow --rate must not look like lost data
        for raw in adc.readings(no_data_timeout=max(3.0, 3 / args.rate)):
            volts = raw * args.vref / ADC_MAX
            print(f"A6: {raw:4d}  {volts:6.3f} V")
            if writer:
                writer.writerow([f"{time.time():.3f}", raw, f"{volts:.4f}"])
            if args.once:
                break
    except KeyboardInterrupt:
        print("\nStopping.")
    except (OSError, RuntimeError) as e:  # includes SerialException and TimeoutError
        sys.exit(f"{args.port}: {e}")
    finally:
        if adc:
            adc.close()
        if log:
            log.close()


if __name__ == "__main__":
    main()
