"""
Read analog inputs AI0, AI1 and AI2 of every NI USB-6000 connected to this PC,
as fast as the device allows.

The USB-6000 has 8 single-ended (RSE) analog inputs, AI0..AI7, with a fixed
+/-10 V range and a 10 kS/s aggregate sample rate shared by all channels.

Requirements
------------
1) NI-DAQmx driver (from ni.com) - the device must show up in NI MAX.
2) Python package:  pip install nidaqmx

Usage
-----
    python ni_usb6000_read_ai.py                 # read AI0-AI2 continuously, fastest rate
    python ni_usb6000_read_ai.py --csv ai_log.csv   # also save every sample
    python ni_usb6000_read_ai.py --rate 1000     # slower: 1000 S/s per channel (1 ms)
    python ni_usb6000_read_ai.py --once          # read AI0-AI2 one time and exit
    python ni_usb6000_read_ai.py --device Dev1   # only one specific device

Sample time
-----------
The USB-6000 has one ADC that scans the channels one after another, with a
total limit of 10 kS/s shared by all channels read. Reading only the 3
channels in CHANNELS gives the fastest rate per channel:
    10000 / 3 = ~3333 S/s per channel -> sample time = 1 / 3333 = ~0.3 ms
By default the script uses this maximum. The exact rate the device runs at
is printed at startup (the driver may round it slightly).
"""

import argparse
import csv
import sys
import time
from datetime import datetime

try:
    import nidaqmx
    from nidaqmx.constants import AcquisitionType, TerminalConfiguration
    from nidaqmx.system import System
except ImportError:
    sys.exit("The 'nidaqmx' package is missing. Install it with:  pip install nidaqmx")

PRODUCT_TYPE = "USB-6000"
V_MIN, V_MAX = -10.0, 10.0  # the USB-6000's only input range

# Channels to read. Fewer channels = faster rate per channel (10 kS/s total).
CHANNELS = ["ai0", "ai1", "ai2"]


def find_usb6000_devices(name=None):
    """Return the NI USB-6000 devices known to NI-DAQmx (optionally only `name`)."""
    try:
        devices = list(System.local().devices)
    except nidaqmx.errors.DaqNotFoundError:
        sys.exit("NI-DAQmx driver not found. Install NI-DAQmx from ni.com.")

    found = [d for d in devices if d.product_type == PRODUCT_TYPE]
    if name:
        found = [d for d in found if d.name.lower() == name.lower()]
    return found


def make_ai_task(device, rate=None, buffer_seconds=1.0):
    """Create a task with the CHANNELS (AI0-AI2) of `device`.

    With `rate` (samples/s per channel) the task is hardware-timed and
    continuous; without it the task does on-demand (software-timed) reads.
    """
    task = nidaqmx.Task(f"{device.name}_AI")
    for chan in CHANNELS:
        task.ai_channels.add_ai_voltage_chan(
            f"{device.name}/{chan}",
            terminal_config=TerminalConfiguration.RSE,  # USB-6000 is RSE only
            min_val=V_MIN,
            max_val=V_MAX,
        )
    if rate:
        # *** SAMPLE TIME IS SET HERE ***
        # The device's hardware sample clock ticks `rate` times per second;
        # on each tick all channels (AI0..AI7) are sampled once.
        #   sample time = 1 / rate   (default max: 10000/3 = ~3333 S/s -> ~0.3 ms)
        # The buffer holds `buffer_seconds` worth of samples (default 1 s).
        task.timing.cfg_samp_clk_timing(
            rate,
            sample_mode=AcquisitionType.CONTINUOUS,
            samps_per_chan=max(int(rate * buffer_seconds), 2),
        )
    return task


def describe(device):
    chans = [c.name.split("/")[-1] for c in device.ai_physical_chans]
    print(f"  {device.name}: {device.product_type}  S/N {device.serial_num:X}  "
          f"AI: {', '.join(chans)}")


def read_once(devices):
    """Take one sample from AI0-AI2 of every device and print it."""
    for dev in devices:
        with make_ai_task(dev) as task:
            values = task.read()  # one value per channel
            if not isinstance(values, list):
                values = [values]
        print(f"\n{dev.name} ({dev.product_type})")
        for chan, v in zip(task_channel_names(dev), values):
            print(f"  {chan:>4}: {v:+8.4f} V")


def task_channel_names(device):
    return [c.upper() for c in CHANNELS]


def read_continuous(devices, rate, print_every, csv_path):
    """Hardware-timed acquisition on all devices until Ctrl+C.

    Every `print_every` seconds (default 1 s) prints how many samples were
    read per channel, the total so far, the measured rate, and the mean of
    each channel. If `csv_path` is given, every sample is logged.
    (Printing all ~10,000 values per second to the terminal is too slow -
    the device buffer would overflow - so use --csv to see every sample.)
    """
    tasks = []
    writer = None
    csv_file = None
    try:
        for dev in devices:
            # Fastest possible rate per channel = device total (10 kS/s) / channels
            max_rate = dev.ai_max_multi_chan_rate / len(CHANNELS)
            dev_rate = max_rate if rate is None else min(rate, max_rate)
            if rate is not None and dev_rate < rate:
                print(f"  {dev.name}: rate limited to {dev_rate:.0f} S/s per channel "
                      f"(10 kS/s shared by {len(CHANNELS)} channels)")
            task = make_ai_task(dev, rate=dev_rate)
            dev_rate = task.timing.samp_clk_rate  # actual rate the driver set
            print(f"  {dev.name}: reading {', '.join(task_channel_names(dev))} at "
                  f"{dev_rate:.1f} S/s per channel -> sample time {1000.0 / dev_rate:.3f} ms")
            tasks.append((dev, task, dev_rate))

        if csv_path:
            csv_file = open(csv_path, "w", newline="")
            writer = csv.writer(csv_file)
            header = ["timestamp", "device", "sample_index"] + task_channel_names(devices[0])
            writer.writerow(header)

        for _, task, _ in tasks:
            task.start()

        print("\nAcquiring - press Ctrl+C to stop.\n")
        sample_counts = {dev.name: 0 for dev, _, _ in tasks}
        t_start = time.monotonic()
        while True:
            t0 = time.monotonic()
            stamp = datetime.now().isoformat(timespec="milliseconds")
            lines = []
            for dev, task, dev_rate in tasks:
                # Read one block of samples: n = rate x interval samples per
                # channel (at ~3333 S/s x 1 s = ~3333 samples, each ~0.3 ms
                # apart). The block is averaged for printing; the CSV gets
                # every sample.
                n = max(int(dev_rate * print_every), 1)
                data = task.read(number_of_samples_per_channel=n, timeout=print_every + 5)
                # data: list of channels, each a list of n samples
                if data and not isinstance(data[0], list):
                    data = [data]
                names = task_channel_names(dev)
                means = [sum(ch) / len(ch) for ch in data]
                total = sample_counts[dev.name] + len(data[0])
                measured = total / max(time.monotonic() - t_start, 1e-9)
                lines.append(
                    f"{dev.name}: {len(data[0])} samples/ch read "
                    f"(x{len(data)} ch = {len(data[0]) * len(data)} values), "
                    f"total {total}/ch, measured {measured:.0f} S/s/ch | " + "  ".join(
                    f"{nm}={m:+7.3f}V" for nm, m in zip(names, means)))

                if writer:
                    base = sample_counts[dev.name]
                    for i, row in enumerate(zip(*data)):
                        writer.writerow([stamp, dev.name, base + i] + [f"{v:.6f}" for v in row])
                sample_counts[dev.name] += len(data[0])

            print(f"[{stamp}] " + " | ".join(lines))
            if csv_file:
                csv_file.flush()
            # hardware timing paces the loop; this only guards against busy-looping
            elapsed = time.monotonic() - t0
            if elapsed < 0.001:
                time.sleep(print_every)
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        for _, task, _ in tasks:
            task.close()
        if csv_file:
            csv_file.close()
            print(f"Data saved to {csv_path}")


def main():
    p = argparse.ArgumentParser(description="Read AI0-AI2 of NI USB-6000 devices at the fastest rate.")
    p.add_argument("--device", help="Only use this device name (e.g. Dev1); default: all USB-6000s")
    p.add_argument("--once", action="store_true",
                   help="Read AI0-AI2 one time and exit (default: read continuously)")
    p.add_argument("--rate", type=float, default=None,
                   help="Sample rate per channel in S/s (default: fastest possible, "
                        "~3333 S/s = ~0.3 ms with 3 channels)")
    p.add_argument("--interval", type=float, default=1.0,
                   help="Seconds between printed updates (default 1.0)")
    p.add_argument("--csv", help="Log every sample to this CSV file")
    args = p.parse_args()

    devices = find_usb6000_devices(args.device)
    if not devices:
        all_devs = [f"{d.name} ({d.product_type})" for d in System.local().devices]
        msg = f"No {PRODUCT_TYPE} found"
        if args.device:
            msg += f" named '{args.device}'"
        msg += ". NI-DAQmx sees: " + (", ".join(all_devs) if all_devs else "no devices")
        sys.exit(msg + "\nCheck the USB cable and that the device appears in NI MAX.")

    print(f"Found {len(devices)} {PRODUCT_TYPE} device(s):")
    for d in devices:
        describe(d)

    try:
        if args.once:
            read_once(devices)
        else:
            read_continuous(devices, args.rate, args.interval, args.csv)
    except nidaqmx.errors.DaqError as e:
        sys.exit(f"DAQmx error: {e}")


if __name__ == "__main__":
    main()
