"""
Record audio from AI4 of an NI USB-6000 at the full 10 kS/s into a .wav file.

The USB-6000's 10 kS/s limit is shared by all channels read at once, so this
script reads ONLY AI4 to get the full 10,000 samples per second:
    sample time = 1 / 10000 = 0.1 ms
    highest audio frequency captured = 10000 / 2 = 5 kHz (speech quality)

Wiring
------
    audio signal -> AI4      audio ground -> GND
Use line-level audio (e.g. a headphone or line output). A microphone needs a
preamp first. The USB-6000 has no anti-aliasing filter: put a ~4 kHz low-pass
filter in front of AI4, or sounds above 5 kHz turn into false lower tones.

Note: the USB-6000 can run only one analog-input task at a time, so stop
ni_usb6000_read_ai.py (AI0-AI2) before running this script.

Requirements
------------
1) NI-DAQmx driver (from ni.com)
2) pip install nidaqmx

Usage
-----
    python ni_usb6000_audio_ai4.py                       # record until Ctrl+C -> D:\\audio_ai4_<date>_<time>.wav
    python ni_usb6000_audio_ai4.py --seconds 10 --out test.wav   # -> D:\\test.wav

Recordings are saved to the root of the SD card, drive D:\\ (set SAVE_DIR
below to change it). Each file gets the date and time in its name so earlier
recordings are never overwritten.
    python ni_usb6000_audio_ai4.py --full-scale 5        # for louder signals (up to +/-5 V)
"""

import argparse
import os
import sys
import time
import wave
from array import array
from datetime import datetime

try:
    import nidaqmx
    from nidaqmx.constants import AcquisitionType, TerminalConfiguration
    from nidaqmx.system import System
except ImportError:
    sys.exit("The 'nidaqmx' package is missing. Install it with:  pip install nidaqmx")

PRODUCT_TYPE = "USB-6000"
CHANNEL = "ai4"
RATE = 10000.0     # samples per second = the USB-6000 maximum (one channel)
BLOCK_SECONDS = 0.1  # read 0.1 s (1000 samples) at a time
SAVE_DIR = "D:\\"   # SD card root on the LattePanda - WAV files are saved here


def find_device(name=None):
    try:
        devices = [d for d in System.local().devices if d.product_type == PRODUCT_TYPE]
    except nidaqmx.errors.DaqNotFoundError:
        sys.exit("NI-DAQmx driver not found. Install NI-DAQmx from ni.com.")
    if name:
        devices = [d for d in devices if d.name.lower() == name.lower()]
    if not devices:
        sys.exit(f"No {PRODUCT_TYPE} found" + (f" named '{name}'" if name else "")
                 + ". Check the USB cable and NI MAX.")
    if len(devices) > 1:
        print(f"Several {PRODUCT_TYPE}s found; using {devices[0].name} (pick one with --device).")
    return devices[0]


def record(device, out_path, seconds, full_scale):
    with nidaqmx.Task("AI4_audio") as task:
        task.ai_channels.add_ai_voltage_chan(
            f"{device.name}/{CHANNEL}",
            terminal_config=TerminalConfiguration.RSE,  # USB-6000 is RSE only
            min_val=-10.0, max_val=10.0,
        )
        # *** SAMPLE TIME IS SET HERE ***
        # Hardware clock at 10,000 samples per second -> one sample every 0.1 ms.
        # Buffer holds 2 s of samples so short pauses in Python don't lose data.
        rate = min(RATE, device.ai_max_single_chan_rate)
        task.timing.cfg_samp_clk_timing(
            rate, sample_mode=AcquisitionType.CONTINUOUS, samps_per_chan=int(rate * 2))
        rate = task.timing.samp_clk_rate  # the exact rate the driver set
        wav_rate = int(round(rate))

        block = int(rate * BLOCK_SECONDS)
        total_target = int(rate * seconds) if seconds else None
        scale = 32767.0 / full_scale  # volts -> 16-bit WAV value

        with wave.open(out_path, "wb") as wav:
            wav.setnchannels(1)
            wav.setsampwidth(2)       # 16-bit
            wav.setframerate(wav_rate)

            print(f"{device.name}/{CHANNEL.upper()}: {rate:.0f} S/s -> sample time "
                  f"{1000.0 / rate:.3f} ms, audio up to {rate / 2:.0f} Hz")
            print(f"WAV full scale = +/-{full_scale} V. Recording to {out_path}"
                  + (f" for {seconds} s" if seconds else " - press Ctrl+C to stop") + "...")

            task.start()
            total = clipped = 0
            peak = 0.0
            t_last = time.monotonic()
            try:
                while total_target is None or total < total_target:
                    n = block if total_target is None else min(block, total_target - total)
                    volts = task.read(number_of_samples_per_channel=n, timeout=5.0)
                    pcm = array("h")
                    for v in volts:
                        s = int(round(v * scale))
                        if s > 32767 or s < -32768:
                            clipped += 1
                            s = max(-32768, min(32767, s))
                        pcm.append(s)
                        peak = max(peak, abs(v))
                    if sys.byteorder == "big":
                        pcm.byteswap()  # WAV data is little-endian
                    wav.writeframes(pcm.tobytes())
                    total += len(volts)

                    if time.monotonic() - t_last >= 1.0:
                        t_last = time.monotonic()
                        print(f"  {total / rate:6.1f} s recorded, {total} samples, "
                              f"peak {peak:.2f} V" + (f", {clipped} clipped!" if clipped else ""))
            except KeyboardInterrupt:
                print("\nStopped by user.")

    print(f"Saved {out_path}: {total} samples = {total / rate:.2f} s at {wav_rate} Hz, "
          f"peak {peak:.2f} V")
    if clipped:
        print(f"Warning: {clipped} samples were louder than +/-{full_scale} V and were clipped. "
              f"Use a larger --full-scale (e.g. {min(10, round(peak + 0.5, 1))}).")
    elif 0 < peak < full_scale / 10:
        print(f"Tip: the signal is quiet. --full-scale {max(round(peak * 1.2, 2), 0.05)} "
              f"would make the recording louder.")


def main():
    p = argparse.ArgumentParser(description="Record AI4 of an NI USB-6000 at 10 kS/s to a WAV file.")
    p.add_argument("--out", default=None,
                   help=f"Output WAV file name, saved in {SAVE_DIR} "
                        f"(default: audio_ai4_<date>_<time>.wav)")
    p.add_argument("--seconds", type=float, default=None,
                   help="Recording length in seconds (default: until Ctrl+C)")
    p.add_argument("--full-scale", type=float, default=2.0,
                   help="Voltage that maps to maximum WAV loudness (default 2.0 V, "
                        "suits line-level audio; max 10)")
    p.add_argument("--device", help="Device name, e.g. Dev1 (default: first USB-6000 found)")
    args = p.parse_args()
    if not 0 < args.full_scale <= 10:
        sys.exit("--full-scale must be between 0 and 10 V.")

    if not os.path.isdir(SAVE_DIR):
        sys.exit(f"Drive {SAVE_DIR} not found. Is the SD card inserted?")
    name = args.out or f"audio_ai4_{datetime.now():%Y%m%d_%H%M%S}.wav"
    if not name.lower().endswith(".wav"):
        name += ".wav"
    out_path = os.path.join(SAVE_DIR, os.path.basename(name))

    device = find_device(args.device)
    try:
        record(device, out_path, args.seconds, args.full_scale)
    except nidaqmx.errors.DaqError as e:
        sys.exit(f"DAQmx error: {e}\n(Is ni_usb6000_read_ai.py still running? "
                 f"The USB-6000 runs one analog-input task at a time.)")


if __name__ == "__main__":
    main()
