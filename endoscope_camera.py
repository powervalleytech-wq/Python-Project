"""Live viewer for a USB endoscopic camera using OpenCV.

Most USB endoscopes/borescopes are standard UVC webcams, so OpenCV can open
them like any other camera. Run with --list to find the right index first.

Usage:
    python endoscope_camera.py --list
    python endoscope_camera.py                 # auto-picks the external camera
    python endoscope_camera.py --index 1 --width 1280 --height 720
    python endoscope_camera.py --name endoscope

With no --index or --name, the script skips cameras that look built-in (laptop
webcams) and opens the first external one. Press n to switch cameras.

Keys in the viewer window:
    q / Esc  quit
    s        save a snapshot (PNG)
    r        start/stop recording video (AVI)
    c        toggle contrast enhancement (CLAHE)
    h / v    flip horizontally / vertically
    o        rotate 90 degrees
    + / -    digital zoom in / out
    i        toggle on-screen info overlay
    n        switch to the next camera

Requires: pip install opencv-python
Optional on Windows: pip install pygrabber   (shows camera names)
"""

import argparse
import os
import platform
import sys
import time
from datetime import datetime

import cv2

# Name fragments of laptop/built-in webcams, skipped when auto-picking a camera.
BUILT_IN_CAMERA_HINTS = ("integrated", "built-in", "builtin", "internal", "facetime",
                         "truevision", "user facing", "front", "ir camera")


def default_backend():
    """Pick the capture backend that works best for USB cameras on this OS."""
    system = platform.system()
    if system == "Windows":
        return cv2.CAP_DSHOW
    if system == "Linux":
        return cv2.CAP_V4L2
    if system == "Darwin":
        return cv2.CAP_AVFOUNDATION
    return cv2.CAP_ANY


def list_cameras(max_index=10, backend=None):
    """Probe camera indices and return the ones that deliver frames."""
    backend = default_backend() if backend is None else backend
    found = []
    for index in range(max_index):
        cap = cv2.VideoCapture(index, backend)
        if cap.isOpened():
            ok, frame = cap.read()
            if ok and frame is not None:
                h, w = frame.shape[:2]
                found.append((index, w, h))
        cap.release()
    return found


def camera_names():
    """Return {index: device name} where the OS lets us look names up."""
    names = {}
    system = platform.system()
    if system == "Windows":
        # pygrabber lists DirectShow devices in the same order OpenCV numbers them.
        try:
            from pygrabber.dshow_graph import FilterGraph
            names = dict(enumerate(FilterGraph().get_input_devices()))
        except Exception:
            pass
    elif system == "Linux":
        for index in range(10):
            try:
                with open(f"/sys/class/video4linux/video{index}/name") as f:
                    names[index] = f.read().strip()
            except OSError:
                pass
    return names


def looks_built_in(name):
    return any(hint in name.lower() for hint in BUILT_IN_CAMERA_HINTS)


def pick_camera(cameras, names, wanted_name=None):
    """Choose a camera index from the working cameras found by list_cameras()."""
    indices = [index for index, _, _ in cameras]
    if not indices:
        return None
    if wanted_name:
        for index in indices:
            if wanted_name.lower() in names.get(index, "").lower():
                return index
        print(f"No camera named like '{wanted_name}' found.")
        return None
    external = [i for i in indices if i in names and not looks_built_in(names[i])]
    if external:
        return external[0]
    # Without usable names, assume index 0 is the built-in webcam (true on most
    # laptops) and prefer any other camera.
    others = [i for i in indices if i != 0]
    return others[0] if others else indices[0]


def describe_camera(index, names):
    name = names.get(index)
    return f"camera {index} ({name})" if name else f"camera {index}"


def open_camera(index, width, height, fps, backend=None):
    backend = default_backend() if backend is None else backend
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        return None

    # MJPG lets many endoscopes deliver higher resolutions at full frame rate.
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    if width:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    if height:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if fps:
        cap.set(cv2.CAP_PROP_FPS, fps)
    return cap


def enhance_contrast(frame, clahe):
    """Apply CLAHE on the luminance channel to bring out detail in dark cavities."""
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    l_channel, a, b = cv2.split(lab)
    l_channel = clahe.apply(l_channel)
    return cv2.cvtColor(cv2.merge((l_channel, a, b)), cv2.COLOR_LAB2BGR)


def digital_zoom(frame, zoom):
    if zoom <= 1.0:
        return frame
    h, w = frame.shape[:2]
    new_w, new_h = int(w / zoom), int(h / zoom)
    x0, y0 = (w - new_w) // 2, (h - new_h) // 2
    crop = frame[y0:y0 + new_h, x0:x0 + new_w]
    return cv2.resize(crop, (w, h), interpolation=cv2.INTER_LINEAR)


def draw_overlay(frame, lines, recording):
    y = 25
    for text in lines:
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 1, cv2.LINE_AA)
        y += 24
    if recording:
        cv2.circle(frame, (frame.shape[1] - 25, 25), 10, (0, 0, 255), -1)


def timestamp():
    return datetime.now().strftime("%Y%m%d_%H%M%S")


def report_opened(cap, index, names):
    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"Opened {describe_camera(index, names)} at {actual_w}x{actual_h}.")


def run(args):
    os.makedirs(args.output, exist_ok=True)

    names = camera_names()
    cameras = []
    if args.index is None:
        print("Looking for cameras ...")
        cameras = list_cameras()
        args.index = pick_camera(cameras, names, args.name)
        if args.index is None:
            print("No usable camera found. Check the USB connection or use --index.")
            return 1

    cap = open_camera(args.index, args.width, args.height, args.fps)
    if cap is None:
        print(f"Could not open camera {args.index}. Try --list to find the endoscope.")
        return 1
    report_opened(cap, args.index, names)
    print("Press 'n' to switch cameras, 'q' to quit.")

    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    window = "Endoscope"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)

    enhance = False
    flip_h = flip_v = False
    rotation = 0
    zoom = 1.0
    show_info = True
    writer = None
    failures = 0
    fps_value, frame_count, fps_timer = 0.0, 0, time.time()

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                failures += 1
                if failures > 30:
                    print("Lost connection to the camera.")
                    break
                continue
            failures = 0

            if flip_h and flip_v:
                frame = cv2.flip(frame, -1)
            elif flip_h:
                frame = cv2.flip(frame, 1)
            elif flip_v:
                frame = cv2.flip(frame, 0)
            for _ in range(rotation):
                frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)
            if enhance:
                frame = enhance_contrast(frame, clahe)
            frame = digital_zoom(frame, zoom)

            # Record the processed image without the text overlay.
            if writer is not None:
                if (frame.shape[1], frame.shape[0]) != writer_size:
                    frame_to_write = cv2.resize(frame, writer_size)
                else:
                    frame_to_write = frame
                writer.write(frame_to_write)

            frame_count += 1
            elapsed = time.time() - fps_timer
            if elapsed >= 1.0:
                fps_value = frame_count / elapsed
                frame_count, fps_timer = 0, time.time()

            display = frame.copy()
            if show_info:
                draw_overlay(display, [
                    f"{frame.shape[1]}x{frame.shape[0]}  {fps_value:.1f} fps",
                    f"Zoom {zoom:.1f}x  CLAHE {'on' if enhance else 'off'}",
                    "s:snap r:rec c:contrast h/v:flip o:rotate +/-:zoom",
                    "n:next camera i:info q:quit",
                ], writer is not None)
            cv2.imshow(window, display)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord("s"):
                path = os.path.join(args.output, f"snapshot_{timestamp()}.png")
                cv2.imwrite(path, frame)
                print(f"Saved {path}")
            elif key == ord("r"):
                if writer is None:
                    path = os.path.join(args.output, f"video_{timestamp()}.avi")
                    writer_size = (frame.shape[1], frame.shape[0])
                    rec_fps = cap.get(cv2.CAP_PROP_FPS) or 30
                    if rec_fps <= 0 or rec_fps > 120:
                        rec_fps = 30
                    writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"XVID"),
                                             rec_fps, writer_size)
                    print(f"Recording to {path}")
                else:
                    writer.release()
                    writer = None
                    print("Recording stopped.")
            elif key == ord("c"):
                enhance = not enhance
            elif key == ord("h"):
                flip_h = not flip_h
            elif key == ord("v"):
                flip_v = not flip_v
            elif key == ord("o"):
                rotation = (rotation + 1) % 4
            elif key in (ord("+"), ord("=")):
                zoom = min(zoom + 0.25, 4.0)
            elif key in (ord("-"), ord("_")):
                zoom = max(zoom - 0.25, 1.0)
            elif key == ord("i"):
                show_info = not show_info
            elif key == ord("n"):
                if not cameras:
                    cameras = list_cameras()
                indices = [index for index, _, _ in cameras]
                if len(indices) < 2:
                    print("No other camera found.")
                    continue
                if writer is not None:
                    writer.release()
                    writer = None
                    print("Recording stopped (camera switched).")
                position = indices.index(args.index) if args.index in indices else -1
                next_index = indices[(position + 1) % len(indices)]
                cap.release()
                cap = open_camera(next_index, args.width, args.height, args.fps)
                if cap is None:
                    print(f"Could not open camera {next_index}.")
                    break
                args.index = next_index
                failures = 0
                report_opened(cap, args.index, names)
    finally:
        if writer is not None:
            writer.release()
        cap.release()
        cv2.destroyAllWindows()
    return 0


def main():
    parser = argparse.ArgumentParser(description="View a USB endoscopic camera with OpenCV.")
    parser.add_argument("--index", type=int, default=None,
                        help="camera index (default: pick the first external camera)")
    parser.add_argument("--name", default=None,
                        help="open the camera whose device name contains this text")
    parser.add_argument("--width", type=int, default=1280, help="requested frame width")
    parser.add_argument("--height", type=int, default=720, help="requested frame height")
    parser.add_argument("--fps", type=int, default=30, help="requested frame rate")
    parser.add_argument("--output", default="captures", help="folder for snapshots and videos")
    parser.add_argument("--list", action="store_true", help="list available cameras and exit")
    args = parser.parse_args()

    if args.list:
        cameras = list_cameras()
        if not cameras:
            print("No cameras found. Check the USB connection.")
            return 1
        names = camera_names()
        auto = pick_camera(cameras, names)
        for index, w, h in cameras:
            note = "  <- opened by default" if index == auto else ""
            label = describe_camera(index, names)
            print(f"{label[0].upper()}{label[1:]}: {w}x{h}{note}")
        if platform.system() == "Windows" and not names:
            print("Tip: pip install pygrabber to show camera names.")
        return 0

    return run(args)


if __name__ == "__main__":
    sys.exit(main())
