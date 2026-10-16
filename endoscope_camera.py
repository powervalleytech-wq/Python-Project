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
    f        toggle face recognition
    n        switch to the next camera
    e        enroll the largest face in view (asks for a name in the terminal)

Face recognition uses OpenCV's YuNet detector and SFace recognizer. The two
model files are downloaded into --models on first use. Known people are read
from --faces, one sub-folder per person containing photos of their face:
    faces/Alice/1.jpg
    faces/Bob/photo.png

Requires: pip install opencv-python numpy   (OpenCV 4.5.4 or newer)
"""

import argparse
import os
import platform
import sys
import time
import urllib.request
from datetime import datetime

import cv2
import numpy as np

MODEL_BASE_URL = "https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models/"
DETECTOR_MODEL = "face_detection_yunet_2023mar.onnx"
RECOGNIZER_MODEL = "face_recognition_sface_2021dec.onnx"
MODEL_URLS = {
    DETECTOR_MODEL: MODEL_BASE_URL + "face_detection_yunet/" + DETECTOR_MODEL,
    RECOGNIZER_MODEL: MODEL_BASE_URL + "face_recognition_sface/" + RECOGNIZER_MODEL,
}
# Cosine similarity above which two SFace embeddings are the same person.
MATCH_THRESHOLD = 0.363
IMAGE_EXTENSIONS = (".jpg", ".jpeg", ".png", ".bmp")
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


def ensure_model(models_dir, filename):
    """Return the path to a model file, downloading it if it is missing."""
    path = os.path.join(models_dir, filename)
    # Guard against a Git LFS pointer file left by a bad download.
    if os.path.exists(path) and os.path.getsize(path) > 10000:
        return path
    os.makedirs(models_dir, exist_ok=True)
    print(f"Downloading {filename} ...")
    tmp_path = path + ".part"
    urllib.request.urlretrieve(MODEL_URLS[filename], tmp_path)
    os.replace(tmp_path, path)
    return path


class FaceRecognizer:
    """Detects faces with YuNet and identifies them with SFace embeddings."""

    def __init__(self, models_dir, faces_dir, threshold=MATCH_THRESHOLD):
        self.faces_dir = faces_dir
        self.threshold = threshold
        self.detector = cv2.FaceDetectorYN.create(
            ensure_model(models_dir, DETECTOR_MODEL), "", (320, 320), 0.8, 0.3, 5000)
        self.recognizer = cv2.FaceRecognizerSF.create(
            ensure_model(models_dir, RECOGNIZER_MODEL), "")
        self.known = []  # list of (name, embedding)
        self.load_known_faces()

    def detect(self, frame):
        h, w = frame.shape[:2]
        self.detector.setInputSize((w, h))
        _, faces = self.detector.detect(frame)
        return [] if faces is None else list(faces)

    def embed(self, frame, face):
        aligned = self.recognizer.alignCrop(frame, face)
        return aligned, self.recognizer.feature(aligned)

    def load_known_faces(self):
        self.known = []
        if not os.path.isdir(self.faces_dir):
            return
        for name in sorted(os.listdir(self.faces_dir)):
            person_dir = os.path.join(self.faces_dir, name)
            if not os.path.isdir(person_dir):
                continue
            for filename in sorted(os.listdir(person_dir)):
                if not filename.lower().endswith(IMAGE_EXTENSIONS):
                    continue
                image = cv2.imread(os.path.join(person_dir, filename))
                if image is None:
                    continue
                faces = self.detect(image)
                if not faces:
                    print(f"No face found in {name}/{filename}, skipping.")
                    continue
                largest = max(faces, key=lambda f: f[2] * f[3])
                self.known.append((name, self.embed(image, largest)[1]))
        people = sorted({name for name, _ in self.known})
        print(f"Loaded {len(self.known)} face image(s) for {len(people)} person(s): "
              f"{', '.join(people) or 'none'}")

    def identify(self, embedding):
        best_name, best_score = "Unknown", 0.0
        for name, known_embedding in self.known:
            score = self.recognizer.match(embedding, known_embedding,
                                          cv2.FaceRecognizerSF_FR_COSINE)
            if score > best_score:
                best_name, best_score = name, score
        if best_score < self.threshold:
            return "Unknown", best_score
        return best_name, best_score

    def recognize(self, frame):
        """Return a list of (box, name, score) for every face in the frame."""
        results = []
        for face in self.detect(frame):
            _, embedding = self.embed(frame, face)
            name, score = self.identify(embedding)
            results.append((face[:4].astype(int), name, score))
        return results

    def enroll(self, frame, name):
        """Save the largest face in the frame under faces/<name>/ and remember it."""
        faces = self.detect(frame)
        if not faces:
            return False
        largest = max(faces, key=lambda f: f[2] * f[3])
        _, embedding = self.embed(frame, largest)
        person_dir = os.path.join(self.faces_dir, name)
        os.makedirs(person_dir, exist_ok=True)
        # Save the full frame so the face is re-detected the same way on reload.
        cv2.imwrite(os.path.join(person_dir, f"{timestamp()}.jpg"), frame)
        self.known.append((name, embedding))
        return True


def draw_faces(frame, results):
    for (x, y, w, h), name, score in results:
        color = (0, 200, 0) if name != "Unknown" else (0, 0, 255)
        cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
        label = f"{name} {score:.2f}"
        cv2.putText(frame, label, (x, max(y - 8, 15)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, color, 2, cv2.LINE_AA)


def load_face_recognizer(args):
    try:
        return FaceRecognizer(args.models, args.faces)
    except Exception as exc:  # download failure, missing OpenCV support, bad model
        print(f"Face recognition unavailable: {exc}")
        return None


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
    face_recognizer = None
    face_enabled = False
    face_results = []
    if args.recognize:
        face_recognizer = load_face_recognizer(args)
        face_enabled = face_recognizer is not None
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
            if face_enabled:
                face_results = face_recognizer.recognize(frame)
                draw_faces(display, face_results)
            if show_info:
                draw_overlay(display, [
                    f"{frame.shape[1]}x{frame.shape[0]}  {fps_value:.1f} fps",
                    f"Zoom {zoom:.1f}x  CLAHE {'on' if enhance else 'off'}  "
                    f"Faces {'on (' + str(len(face_results)) + ')' if face_enabled else 'off'}",
                    "s:snap r:rec c:contrast h/v:flip o:rotate +/-:zoom",
                    "f:faces e:enroll i:info q:quit",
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
                face_results = []
                report_opened(cap, args.index, names)
            elif key == ord("f"):
                if face_recognizer is None:
                    face_recognizer = load_face_recognizer(args)
                face_enabled = face_recognizer is not None and not face_enabled
                face_results = []
            elif key == ord("e"):
                if face_recognizer is None:
                    face_recognizer = load_face_recognizer(args)
                if face_recognizer is not None:
                    # The video pauses while the name is typed in the terminal.
                    name = input("Name for the face in view (blank to cancel): ").strip()
                    if name and face_recognizer.enroll(frame, name):
                        print(f"Enrolled {name}.")
                        face_enabled = True
                    elif name:
                        print("No face found in the current frame.")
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
    parser.add_argument("--recognize", action="store_true",
                        help="start with face recognition turned on")
    parser.add_argument("--faces", default="faces",
                        help="folder of known faces, one sub-folder per person")
    parser.add_argument("--models", default="models",
                        help="folder for the face detection/recognition model files")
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
