"""Live depth and 3D point cloud from your webcam with Depth Anything 3.

    uv run tools/live.py           # MacBook camera, starts on DA3-BASE at 392 px
    uv run tools/live.py --model 1 --res 280
    uv run tools/live.py --model 5 --hfov 93 --no-mirror --source 1   # metres, belt camera (ELP, 93° wide)
    uv run tools/live.py --no-view --model 5 --hfov 75 --source 0  # log close zones, no windows
    uv run tools/live.py --source http://127.0.0.1:8080/stream --model 5 --hfov 93 --belt 127.0.0.1:8090
                                    # Pi's camera in, and each red zone runs its motor on the Pi

Windows: the camera, the depth map with a speed readout, and a browser tab with the
live 3D point cloud (http://127.0.0.1:8766). The 3D view has two modes:
    live frame   the current frame in 3D, replaced every frame
    build map    keyframes accumulate into a map of the room as you move the camera,
                 using DA3's camera-pose output on [last keyframe, current frame] pairs.
                 Needs a model with a camera head (SMALL, BASE, LARGE-1.1). It drifts.

Belt zones: both windows show six motor zones (Far-Left, Left, Near-Left,
Near-Right, Right, Far-Right; straight ahead is left out) in a band along the bottom. A zone turns red
when its nearest 10% of pixels is closer than --zone-near (default 0.5) times the frame's
median depth; the number in each zone is that ratio. Left and right are the camera's own
view, so they stay right when the picture is mirrored. Use --no-mirror for a chest camera.

Metres: models 1-4 give relative depth (right shape, unknown scale). Model 5, DA3METRIC-LARGE,
gives metres: metres = focal length (pixels, at the model's input size) x output / 300. The
focal length comes from the camera's horizontal field of view, --hfov (default 75°, a guess:
a wrong field of view scales every distance). With it the zones show metres and alert when
their nearest part is closer than --zone-metres (default 1.0).

Closeness: without --belt, a red zone's box shows how close it is as a %, rising from 1% at the
alert distance to 100% at --zone-full (default 0.3) times it: 0.3 m with --zone-metres 1.0.

Belt motors: with --belt HOST:PORT, every depth frame tells tools/belt_gpio.py on the belt's Pi
what each zone's motor should do; it drives one motor pin per zone with PWM, harder the higher the
level. A red zone's motor pulses at --motor-strength (default 100): one --pulse-on (0.1 s) pulse
every --pulse-slow (1.5) seconds at the alert distance, the gap shrinking in step with the distance
until it runs steady at --pulse-solid (0.1) metres and closer. A clear zone's motor is off. Start
belt_gpio.py and an SSH tunnel to it first (docs/raspberry-pi.md). If the frames stop, the Pi sets
every pin low. The motors start off: click the MOTORS button at the top left of the camera window,
or press b, to turn them on, and again to turn them off, which sets every pin low at once. With
--no-view there is no button, so they run from the start. Click a zone's box in the camera window
to run its motor steady by hand, whether MOTORS is on or off, and click it again to stop it;
turning MOTORS off stops those too.

Sliders: under the button, Strength sets the motor level (with --belt) and Distance the alert
distance in metres (model 5); click or drag along them, or use the keys below. They start from
--motor-strength and --zone-metres each run.

Keys (with the camera or depth window focused):
    1 2 3 4 5 switch model: SMALL, BASE, MONO-LARGE, LARGE-1.1, METRIC-LARGE (first switch loads it)
    r         cycle input resolution 280 / 392 / 504 px
    s         toggle flicker smoothing (depth window)
    m         toggle 3D mode: live frame / build map
    c         clear the map
    z         toggle the belt zones
    b         turn the belt motors on/off (with --belt; same as the camera window's button)
    click a zone (camera window, with --belt): run that zone's motor by hand, click again to stop
    [ ]       motor strength down/up 5% (with --belt)
    - =       alert distance down/up 0.05 m
    q / Esc   quit

Test without a camera:  uv run tools/live.py --source footage/clip.mp4 --headless 120
"""

import os
import sys

os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")  # torch + pycolmap both ship libomp
os.environ.setdefault("DA3_LOG_LEVEL", "ERROR")
os.environ.setdefault("PYTORCH_ENABLE_MPS_FALLBACK", "1")

import argparse
import json
import select
import socket
import struct
import threading
import time
import warnings
import webbrowser
from dataclasses import dataclass
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2
import matplotlib
import numpy as np
import torch
import torch.nn.functional as F

warnings.filterwarnings("ignore")
from depth_anything_3.api import DepthAnything3  # noqa: E402

MODELS = {
    "1": "depth-anything/DA3-SMALL",
    "2": "depth-anything/DA3-BASE",
    "3": "depth-anything/DA3MONO-LARGE",
    "4": "depth-anything/DA3-LARGE-1.1",
    "5": "depth-anything/DA3METRIC-LARGE",
}
HAS_POSE = {"1", "2", "4"}  # MONO-LARGE and METRIC-LARGE have no camera head
METRIC = {MODELS["5"]}      # depth in metres once scaled by the focal length
METRIC_FOCAL = 300.0        # DA3METRIC-LARGE: metres = focal (px) x output / 300
RESOLUTIONS = [280, 392, 504]
PATCH = 14
STRIDE = 2               # 3D: keep every 2nd pixel in each direction
FALLBACK_HFOV = 75.0     # degrees, default --hfov, for models that don't predict intrinsics
MAX_KEYFRAMES = 120
KEYFRAME_ANGLE = 10.0    # degrees of rotation from the last keyframe before adding a new one
KEYFRAME_DIST = 0.15     # translation (in units of the first frame's median depth)
# Spectral_r as an OpenCV lookup table (BGR): far = blue/purple, near = red
LUT = (matplotlib.colormaps["Spectral_r"](np.linspace(0, 1, 256))[:, :3] * 255).astype(np.uint8)[:, ::-1]
CAM_WIN, DEPTH_WIN = "DA3 camera", "DA3 depth"
CV_TO_GL = np.diag([1.0, -1.0, -1.0, 1.0])  # OpenCV camera axes (y down, z forward) -> three.js (y up, -z forward)
# Belt zones (docs/design.md): three motors on each side flank the central view.
# Fractions of the image width in the camera's own (unmirrored) view.
ZONES = [
    ("Far-Left", 0.0, 0.4 / 3),
    ("Left", 0.4 / 3, 0.8 / 3),
    ("Near-Left", 0.8 / 3, 0.4),
    ("Near-Right", 0.6, 0.6 + 0.4 / 3),
    ("Right", 0.6 + 0.4 / 3, 0.6 + 0.8 / 3),
    ("Far-Right", 0.6 + 0.8 / 3, 1.0),
]
ZONE_BAND = (0.70, 1.00)  # rows checked, as fractions of the image height: the bottom 30%
ZONE_PERCENTILE = 10      # a zone's distance is the depth of its nearest 10% of pixels
ZONE_FULL = 0.3           # motor strength is full at this fraction of the alert distance (--zone-full)
BELT_PROTOCOL = "3"       # tools/belt_gpio.py's PROTOCOL: a strength 0-100 per zone, steady or pulsing
PULSE_ON = 0.1            # seconds each pulse lasts (--pulse-on)
PULSE_SLOW = 1.5          # seconds from one pulse to the next at the alert distance (--pulse-slow)
PULSE_SOLID = 0.1         # metres at and below which a red zone's motor runs steady (--pulse-solid)


def nearest_multiple(x: int, p: int) -> int:
    down = (x // p) * p
    return max(p, down + p if abs(down + p - x) <= abs(x - down) else down)


@dataclass
class Result:
    depth: np.ndarray            # (N, h, w)
    conf: np.ndarray | None      # (N, h, w)
    ext: np.ndarray | None       # (N, 3, 4) world-to-camera, view 0 = identity
    K: np.ndarray | None         # (N, 3, 3) at model resolution


class DepthEngine:
    """Loads models on demand, runs them, and turns depth into colours and 3D points."""

    def __init__(self, device: str, hfov: float = FALLBACK_HFOV):
        self.device = device
        if device == "cuda":
            torch.backends.cudnn.benchmark = True
            torch.backends.cuda.matmul.allow_tf32 = True
            torch.backends.cudnn.allow_tf32 = True
        self.hfov = hfov  # camera's horizontal field of view, for models that don't predict it
        self.models: dict[str, DepthAnything3] = {}
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=device).view(3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225], device=device).view(3, 1, 1)
        self.grids: dict[tuple[int, int], tuple[np.ndarray, np.ndarray]] = {}
        self.reset_smoothing()

    def reset_smoothing(self):
        self.prev = None
        self.range = None

    def model(self, name: str) -> DepthAnything3:
        if name not in self.models:
            self.models[name] = DepthAnything3.from_pretrained(name).to(self.device).eval()
        return self.models[name]

    def prep(self, rgb: np.ndarray, res: int) -> tuple[torch.Tensor, np.ndarray]:
        """Same resize + normalisation as DA3's own preprocessing, done on the GPU.
        Returns the model input (3, H, W) and a strided RGB image for point colours."""
        h, w = rgb.shape[:2]
        scale = res / max(h, w)
        tw, th = nearest_multiple(round(w * scale), PATCH), nearest_multiple(round(h * scale), PATCH)
        x = torch.from_numpy(rgb).to(self.device).permute(2, 0, 1)[None].float().div_(255)
        x = F.interpolate(x, size=(th, tw), mode="bilinear", antialias=True, align_corners=False)[0]
        colours = (x[:, ::STRIDE, ::STRIDE].clamp(0, 1) * 255).byte().permute(1, 2, 0).cpu().numpy()
        return (x - self.mean) / self.std, colours

    def run(self, name: str, xs: list[torch.Tensor]) -> Result:
        with torch.inference_mode():
            out = self.model(name).forward(torch.stack(xs)[None], None, None, [], False, False, "first")
        n, (h, w) = len(xs), xs[0].shape[-2:]
        get = lambda k, shape: out[k].float().reshape(shape).cpu().numpy() if k in out else None  # noqa: E731
        depth, K = get("depth", (n, h, w)), get("intrinsics", (n, 3, 3))
        if K is None:  # MONO-LARGE and METRIC-LARGE don't predict intrinsics: use --hfov
            K = np.repeat(fallback_K(h, w, self.hfov)[None], n, axis=0)
        if name in METRIC:  # focal length in pixels at the model's input size
            depth = depth * ((K[:, 0, 0] + K[:, 1, 1]) / 2 / METRIC_FOCAL)[:, None, None]
        return Result(depth, get("depth_conf", (n, h, w)), get("extrinsics", (n, 3, 4)), K)

    def depth(self, name: str, rgb: np.ndarray, res: int) -> np.ndarray:
        return self.run(name, [self.prep(rgb, res)[0]]).depth[0]

    def colourise(self, depth: np.ndarray, smooth: bool) -> np.ndarray:
        prev, prev_range = self.prev, self.range  # read once: the GUI thread may reset these
        disp = 1.0 / np.clip(depth, 1e-6, None)
        disp /= np.median(disp)
        if smooth and prev is not None and prev.shape == disp.shape:
            # Fit this frame's inverse depth to the previous one (scale + shift) so the
            # model's per-frame scale jumps don't show up as colour flicker.
            a = disp[::4, ::4].ravel()
            A = np.stack([a, np.ones_like(a)], axis=1)
            s, t = np.linalg.lstsq(A, prev[::4, ::4].ravel(), rcond=None)[0]
            if s > 0:
                disp = s * disp + t
        self.prev = disp
        lo, hi = np.percentile(disp, [2, 98])
        if smooth and prev_range is not None:
            lo, hi = 0.85 * prev_range[0] + 0.15 * lo, 0.85 * prev_range[1] + 0.15 * hi
        self.range = (lo, hi)
        norm = np.clip((disp - lo) / max(hi - lo, 1e-6), 0, 1)
        return LUT[(norm * 255).astype(np.uint8)]

    def unproject(self, depth: np.ndarray, K: np.ndarray, conf: np.ndarray | None,
                  colours: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Depth (h, w) -> camera-frame points (OpenCV axes) and their colours, every STRIDE-th
        pixel, minus low-confidence pixels and 'flying' pixels on depth edges."""
        h, w = depth.shape
        if (h, w) not in self.grids:
            ys, xs = np.mgrid[0:h:STRIDE, 0:w:STRIDE].astype(np.float32)
            self.grids[h, w] = (xs + 0.5, ys + 0.5)
        u, v = self.grids[h, w]
        d = depth[::STRIDE, ::STRIDE].astype(np.float32)
        keep = d < 8 * np.median(d)
        # flying pixels: big depth jump within the 3x3 neighbourhood
        k = np.ones((3, 3), np.uint8)
        keep &= cv2.dilate(d, k) / np.maximum(cv2.erode(d, k), 1e-6) < 1.08
        if conf is not None:
            c = conf[::STRIDE, ::STRIDE]
            keep &= c > np.percentile(c, 15)
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        z = d[keep]
        pts = np.stack([(u[keep] - cx) / fx * z, (v[keep] - cy) / fy * z, z], axis=1)
        return pts.astype(np.float32), colours[keep]


@dataclass
class Zone:
    name: str
    x0: float    # left and right edges, as fractions of the displayed image width
    x1: float
    near: float  # zone distance: metres if `metres`, else / frame median depth
    alert: bool
    metres: bool = False
    level: float = 0.0  # motor strength: 0 when clear, then rising to 1 (full) as `near` shrinks

    @property
    def strength(self) -> int:
        """Motor strength in percent, at least 1 while the zone alerts."""
        return max(1, round(self.level * 100)) if self.alert else 0


def zone_states(depth: np.ndarray, threshold: float, mirrored: bool, metres: bool = False,
                full: float = ZONE_FULL) -> list[Zone]:
    """Each zone's distance: in metres when the depth is metric, else relative to the frame's
    median depth. A zone alerts when its nearest part is closer than threshold (metres, or
    x the median), and its motor strength rises from 0 there to 1 at full x threshold.
    depth is as displayed; when the display is mirrored, the camera's Left zone is on the
    right of it."""
    h, w = depth.shape
    band = depth[int(h * ZONE_BAND[0]):int(h * ZONE_BAND[1])]
    unit = 1.0 if metres else max(float(np.median(depth)), 1e-6)
    zones = []
    for name, a, b in ZONES:
        x0, x1 = (1 - b, 1 - a) if mirrored else (a, b)
        near = float(np.percentile(band[:, int(w * x0):int(w * x1)], ZONE_PERCENTILE)) / unit
        level = min(max((threshold - near) / (threshold * (1 - full)), 0.0), 1.0)
        zones.append(Zone(name, x0, x1, near, near < threshold, metres, level))
    return zones


def fallback_K(h: int, w: int, hfov: float = FALLBACK_HFOV) -> np.ndarray:
    f = (w / 2) / np.tan(np.radians(hfov / 2))
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], np.float32)


def load_zone_config(path: str) -> dict:
    """Read configurable distance bands and log settings from JSON at startup."""
    defaults = {
        "very_close_m": 0.10,
        "close_m": 0.30,
        "slightly_close_m": 0.50,
        "log_directory": "outputs",
        "log_repeat_seconds": 1.0,
    }
    config_path = Path(path)
    if not config_path.exists():
        return defaults
    with config_path.open("r", encoding="utf-8") as config_file:
        loaded = json.load(config_file)
    config = {**defaults, **loaded}
    boundaries = (
        config["very_close_m"],
        config["close_m"],
        config["slightly_close_m"],
    )
    if not all(isinstance(value, (int, float)) for value in boundaries):
        raise ValueError("Distance boundaries in the zone config must be numbers.")
    if not 0 < boundaries[0] <= boundaries[1] <= boundaries[2]:
        raise ValueError(
            "Distance boundaries must satisfy 0 < very_close <= close <= slightly_close."
        )
    if config["log_repeat_seconds"] < 0:
        raise ValueError("log_repeat_seconds cannot be negative.")
    return config


def distance_band(distance_m: float, config: dict) -> str | None:
    """Return the configured close-object severity for a measured distance."""
    if distance_m <= config["very_close_m"]:
        return "ZONE 1"
    if distance_m <= config["close_m"]:
        return "ZONE 2"
    if distance_m <= config["slightly_close_m"]:
        return "ZONE 3"
    return None


def timestamped_log_path(log_directory: str) -> Path:
    """Create a unique text-log name using the local startup timestamp."""
    directory = Path(log_directory)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return directory / f"live_log_{timestamp}.txt"


# ---------------------------------------------------------------------------
# Belt motors: zone alerts to tools/belt_gpio.py on the Pi
# ---------------------------------------------------------------------------

def belt_address(text: str) -> tuple[str, int]:
    host, _, port = text.rpartition(":")
    if not port.isdigit():
        raise argparse.ArgumentTypeError("expected HOST:PORT, e.g. 127.0.0.1:8090")
    return host or "127.0.0.1", int(port)


def fraction(text: str) -> float:
    value = float(text)
    if not 0 <= value < 1:
        raise argparse.ArgumentTypeError("must be at least 0 and below 1")
    return value


class Belt(threading.Thread):
    """Tells tools/belt_gpio.py on the Pi what each zone's motor should do, after each depth frame:
    a line with one plan per zone in ZONES order, e.g. "0 0 40/100/900 0 0 40". 0 is off, a
    strength alone is steady, and STRENGTH/ON/OFF pulses, on for ON ms and off for OFF ms; the Pi
    times the pulses. A red zone pulses, once every pulse_slow seconds at the alert distance and
    more often as it gets closer, until it runs steady at pulse_solid metres. A zone turned on by
    hand runs steady. Runs off the model thread so a slow link never holds up the depth, and
    reconnects by itself. The Pi sets every pin low when the lines stop."""

    def __init__(self, address: tuple[str, int], pulse_on: float = PULSE_ON, pulse_slow: float = PULSE_SLOW,
                 pulse_solid: float = PULSE_SOLID):
        super().__init__(daemon=True)
        self.address = address
        self.pulse_on, self.pulse_slow, self.pulse_solid = pulse_on, pulse_slow, pulse_solid
        self.status = "connecting..."
        self.cond = threading.Condition()
        self.levels, self.seq = "", 0
        self.enabled = False  # motors start off; set_enabled() turns them on
        self.level = 100      # motor strength, 0-100 (--motor-strength, the Strength slider)
        self.manual: set[int] = set()  # zones turned on by hand, as indexes into ZONES
        self.zones: list[Zone] = []    # the newest depth frame's zones
        self.far = 1.0                 # the alert distance, where the pulses are slowest
        # per zone: None for off, else (strength, seconds from one pulse to the next; 0 for steady)
        self.plans: list[tuple[int, float] | None] = [None] * len(ZONES)

    def plan(self, i: int, z: Zone | None) -> tuple[int, float] | None:
        if not self.level:
            return None
        if i in self.manual:
            return self.level, 0.0
        if not (self.enabled and z is not None and z.alert):
            return None
        if z.metres:  # 0 at pulse_solid metres and closer, 1 at the alert distance
            f = (z.near - self.pulse_solid) / max(self.far - self.pulse_solid, 1e-6)
        else:  # relative depth has no metres: go by the zone's closeness instead
            f = 1.0 - z.level
        f = min(max(f, 0.0), 1.0)
        return self.level, (self.pulse_on + (self.pulse_slow - self.pulse_on) * f if f > 0 else 0.0)

    def compose(self) -> None:
        """Work out every zone's plan and the line that carries them. Call with self.cond held."""
        zones = self.zones or [None] * len(ZONES)
        self.plans = [self.plan(i, z) for i, z in enumerate(zones)]
        on = round(self.pulse_on * 1000)
        tokens = []
        for p in self.plans:
            off = round((p[1] - self.pulse_on) * 1000) if p is not None and p[1] else 0
            tokens.append("0" if p is None else f"{p[0]}/{on}/{off}" if off > 0 else str(p[0]))
        self.levels = " ".join(tokens)
        self.seq += 1
        self.cond.notify()

    def update(self, zones: list[Zone], far: float) -> None:
        """A new depth frame's zones, and the alert distance they were judged by."""
        with self.cond:
            self.zones, self.far = zones, far
            self.compose()

    def set_enabled(self, on: bool) -> None:
        """Turn the motors on or off. Off also stops the ones turned on by hand, and sends at once,
        so the pins go low without waiting for the next depth frame."""
        with self.cond:
            self.enabled = on
            if not on:
                self.manual.clear()
            self.compose()
        print(f"belt motors: {'on' if on else 'off'}", flush=True)

    def toggle_manual(self, i: int) -> None:
        """Run zone i's motor steady by hand, or stop it if it already is."""
        with self.cond:
            self.manual ^= {i}
            self.compose()
        print(f"belt motor {ZONES[i][0]}: {'on' if i in self.manual else 'off'} by hand", flush=True)

    def set_status(self, status: str) -> None:
        if status != self.status:
            print(f"belt GPIO: {status}", flush=True)
        self.status = status

    def connect(self) -> socket.socket | None:
        host, port = self.address
        try:
            sock = socket.create_connection(self.address, timeout=2.0)
            hello = sock.recv(64).decode(errors="replace").split()
        except OSError as e:
            self.set_status(f"not connected to {host}:{port} ({e.strerror or type(e).__name__})")
            return None
        expected = ["belt-gpio", BELT_PROTOCOL, str(len(ZONES))]
        if hello != expected:
            sock.close()
            if not hello:
                self.set_status("no answer from tools/belt_gpio.py: is it running on the Pi?")
            elif hello[0] == "belt-gpio":
                self.set_status(f"tools/belt_gpio.py on the Pi doesn't match this live.py "
                                f"({' '.join(hello)!r}, expected {' '.join(expected)!r}): copy the current one over")
            else:
                self.set_status(f"unexpected answer {' '.join(hello)!r}")
            return None
        self.set_status(f"connected to {host}:{port}")
        return sock

    @staticmethod
    def alive(sock: socket.socket) -> bool:
        """False once the Pi has hung up, as its watchdog does when the frames pause."""
        try:
            return not select.select([sock], [], [], 0)[0] or bool(sock.recv(64))
        except OSError:
            return False

    def run(self) -> None:
        sock, sent = None, 0
        while True:
            with self.cond:
                self.cond.wait_for(lambda sent=sent: self.seq != sent)
                levels, sent = self.levels, self.seq
            if sock is not None and not self.alive(sock):
                sock.close()
                sock = None
            if sock is None:
                sock = self.connect()
                if sock is None:
                    time.sleep(1.0)  # retry at most once a second
                    continue
            try:
                sock.sendall(f"{levels}\n".encode())
            except OSError as e:
                sock.close()
                sock = None
                self.set_status(f"lost the connection ({e.strerror or type(e).__name__}), reconnecting")


def to4(ext: np.ndarray) -> np.ndarray:
    m = np.eye(4)
    m[:3, :4] = ext
    return m


def transform(pts: np.ndarray, c2w: np.ndarray) -> np.ndarray:
    return (pts @ c2w[:3, :3].T + c2w[:3, 3]).astype(np.float32)


def to_gl(pts: np.ndarray) -> np.ndarray:
    return (pts * np.array([1, -1, -1], np.float32)).astype(np.float32)


# ---------------------------------------------------------------------------
# Streaming points to the browser: long-polled HTTP, no extra dependencies
# ---------------------------------------------------------------------------

def pad4(b: bytes) -> bytes:
    return b + b"\0" * (-len(b) % 4)


class Hub:
    """Latest 3D state, shared between the model thread and the HTTP server threads."""

    def __init__(self):
        self.cond = threading.Condition()
        self.frame_id = 0
        self.epoch = 0
        self.live = (b"", b"", 0)
        self.pose = None
        self.chunks: list[tuple[bytes, bytes, int]] = []
        self.path: list[list[float]] = []
        self.stats: dict = {}
        self.commands: list[dict] = []

    def command(self, cmd: dict) -> None:
        with self.cond:
            self.commands.append(cmd)

    def take_commands(self) -> list[dict]:
        with self.cond:
            cmds, self.commands = self.commands, []
            return cmds

    def clear_map(self) -> None:
        with self.cond:
            self.epoch += 1
            self.chunks, self.path = [], []

    def publish(self, pts_gl, cols, pose_gl, stats, chunk=None, path_point=None) -> None:
        live = (pts_gl.tobytes(), cols.tobytes(), len(pts_gl))
        with self.cond:
            self.live, self.pose, self.stats = live, pose_gl, stats
            if chunk is not None:
                self.chunks.append((chunk[0].tobytes(), chunk[1].tobytes(), len(chunk[0])))
            if path_point is not None:
                self.path.append(path_point)
            self.frame_id += 1
            self.cond.notify_all()

    def snapshot(self, after: int, epoch: int, have: int) -> bytes:
        with self.cond:
            self.cond.wait_for(lambda: self.frame_id > after, timeout=2.0)
            reset = epoch != self.epoch
            start = 0 if reset else min(have, len(self.chunks))
            chunks = self.chunks[start:]
            header = {
                "id": self.frame_id, "epoch": self.epoch, "reset": reset, "chunkStart": start,
                "chunks": [c[2] for c in chunks], "live": self.live[2], "pose": self.pose,
                "path": self.path, "stats": self.stats,
            }
            parts = [self.live[0], pad4(self.live[1])]
            for xyz, rgb, _ in chunks:
                parts += [xyz, pad4(rgb)]
        hdr = json.dumps(header).encode()
        hdr += b" " * (-len(hdr) % 4)
        return struct.pack("<I", len(hdr)) + hdr + b"".join(parts)


def serve(hub: Hub, port: int) -> ThreadingHTTPServer:
    page = Path(__file__).resolve().parent.parent / "web" / "live3d.html"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):  # keep the terminal quiet
            pass

        def send(self, code: int, body: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):  # tab closed or reloaded mid-reply
                pass

        def do_GET(self):
            url = urlparse(self.path)
            if url.path in ("/", "/live3d.html"):
                self.send(200, page.read_bytes(), "text/html; charset=utf-8")
            elif url.path == "/frame":
                q = {k: int(v[0]) for k, v in parse_qs(url.query).items() if v and v[0].lstrip("-").isdigit()}
                body = hub.snapshot(q.get("after", 0), q.get("epoch", -1), q.get("have", 0))
                self.send(200, body, "application/octet-stream")
            else:
                self.send(404, b"not found", "text/plain")

        def do_POST(self):
            if urlparse(self.path).path != "/cmd":
                return self.send(404, b"not found", "text/plain")
            try:
                hub.command(json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0)))))
                self.send(200, b"ok", "text/plain")
            except (ValueError, json.JSONDecodeError):
                self.send(400, b"bad command", "text/plain")

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


# ---------------------------------------------------------------------------
# Model thread
# ---------------------------------------------------------------------------

@dataclass
class Keyframe:
    x: torch.Tensor       # model input, kept on the GPU for the next pair
    c2w: np.ndarray       # camera-to-world (OpenCV axes), world = first keyframe's camera
    depth_w: np.ndarray   # depth in world units


class Worker(threading.Thread):
    """Runs the model on the newest camera frame, as fast as it can, off the GUI thread."""

    def __init__(
        self,
        engine: DepthEngine,
        hub: Hub,
        model_key: str,
        res: int,
        smooth: bool,
        publish_3d: bool = True,
    ):
        super().__init__(daemon=True)
        self.engine, self.hub = engine, hub
        self.model_key, self.res, self.smooth = model_key, res, smooth
        self.publish_3d = publish_3d
        self.mode = "live"
        self.zone_near = 0.5       # alert threshold, as a fraction of the frame's median depth
        self.zone_metres = 1.0     # alert threshold in metres, for metric models
        self.zone_full = ZONE_FULL  # full motor strength at this fraction of the threshold
        self.mirrored = False      # whether submitted frames are mirrored
        self.belt: Belt | None = None  # gets every frame's zone alerts, for the Pi's motor pins
        self.lock = threading.Lock()
        self.frame = None
        self.frame_id = 0
        self.result = None         # (depth BGR image, frame_id, zones)
        self.status = "starting"
        self.note = ""
        self.model_ms = None
        self.fps = None
        self.running = True
        self.reset_map()

    def reset_map(self):
        self.kf: Keyframe | None = None
        self.n_keyframes = 0
        self.K_ema = None
        self.hub.clear_map()

    def submit(self, rgb: np.ndarray) -> None:
        with self.lock:
            self.frame, self.frame_id = rgb, self.frame_id + 1

    def apply_commands(self) -> None:
        for cmd in self.hub.take_commands():
            if cmd.get("mode") in ("live", "map") and cmd["mode"] != self.mode:
                self.mode = cmd["mode"]
                self.reset_map()
            if cmd.get("toggle_mode"):
                self.mode = "map" if self.mode == "live" else "live"
                self.reset_map()
            if cmd.get("clear"):
                self.reset_map()

    def live_step(self, name, x, colours):
        r = self.engine.run(name, [x])
        depth = r.depth[0]
        if not self.publish_3d:
            return depth, None, None, None, None, None
        K = r.K[0]
        # intrinsics are predicted per frame; smooth the focal length so the cloud doesn't breathe
        self.K_ema = K if self.K_ema is None else 0.9 * self.K_ema + 0.1 * K
        d = depth / np.median(depth)
        pts, cols = self.engine.unproject(d, self.K_ema, None if r.conf is None else r.conf[0], colours)
        return depth, to_gl(pts), cols, np.eye(4).tolist(), None, None  # camera at the origin

    def map_step(self, name, x, colours):
        eng = self.engine
        if self.kf is None:  # first keyframe defines the world frame and unit scale
            r = eng.run(name, [x])
            depth_w = r.depth[0] / np.median(r.depth[0])
            c2w = np.eye(4)
            self.kf, self.n_keyframes = Keyframe(x, c2w, depth_w), 1
            pts, cols = eng.unproject(depth_w, r.K[0], r.conf[0], colours)
            pts_gl = to_gl(pts)
            return r.depth[0], pts_gl, cols, (CV_TO_GL @ c2w @ CV_TO_GL).tolist(), (pts_gl, cols), [0.0, 0.0, 0.0]

        r = eng.run(name, [self.kf.x, x])
        valid = r.conf[0] > np.percentile(r.conf[0], 30)
        s = float(np.median(self.kf.depth_w[valid] / np.maximum(r.depth[0][valid], 1e-6)))
        T = to4(r.ext[0]) @ np.linalg.inv(to4(r.ext[1]))  # current camera -> keyframe camera
        T[:3, 3] *= s
        if not np.isfinite(s) or not 0.2 < s < 5 or np.linalg.norm(T[:3, 3]) > 2.0:
            self.note = "lost track: hold still or press c"
            return r.depth[1], None, None, None, None, None
        self.note = ""
        c2w = self.kf.c2w @ T
        depth_w = r.depth[1] * s
        pts, cols = eng.unproject(depth_w, r.K[1], r.conf[1], colours)
        pts_w = to_gl(transform(pts, c2w))
        angle = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1)))
        chunk = path_point = None
        if (angle > KEYFRAME_ANGLE or np.linalg.norm(T[:3, 3]) > KEYFRAME_DIST):
            if self.n_keyframes < MAX_KEYFRAMES:
                self.kf = Keyframe(x, c2w, depth_w)
                self.n_keyframes += 1
                chunk = (pts_w, cols)
                path_point = to_gl(c2w[None, :3, 3])[0].tolist()
            else:
                self.note = f"map full ({MAX_KEYFRAMES} keyframes): press c to clear"
        return r.depth[1], pts_w, cols, (CV_TO_GL @ c2w @ CV_TO_GL).tolist(), chunk, path_point

    def run(self) -> None:
        last_id, last_done, active = 0, None, None
        while self.running:
            self.apply_commands()
            with self.lock:
                rgb, fid = self.frame, self.frame_id
            if rgb is None or fid == last_id:
                time.sleep(0.002)
                continue
            key, res, smooth = self.model_key, self.res, self.smooth
            name = MODELS[key]
            mode = self.mode if key in HAS_POSE else "live"
            try:
                if (key, res) != active:
                    if name not in self.engine.models:
                        self.status = f"loading {name.split('/')[-1]}..."
                    self.engine.model(name)
                    self.engine.reset_smoothing()
                    self.reset_map()
                    active, last_done, self.fps, self.model_ms = (key, res), None, None, None
                    self.status = "warming up..."
                t0 = time.perf_counter()
                x, colours = self.engine.prep(rgb, res)
                step = self.map_step if mode == "map" else self.live_step
                depth, pts, cols, pose, chunk, path_point = step(name, x, colours)
                ms = (time.perf_counter() - t0) * 1000
                vis = self.engine.colourise(depth, smooth)
                metric = name in METRIC
                zones = zone_states(depth, self.zone_metres if metric else self.zone_near, self.mirrored, metric,
                                    self.zone_full)
            except Exception as e:  # show it in the window instead of silently freezing
                self.status = f"error: {type(e).__name__}: {e}"[:90]
                print(self.status, flush=True)
                last_id, active = fid, None
                time.sleep(0.5)
                continue
            if self.belt is not None:
                self.belt.update(zones, self.zone_metres if metric else self.zone_near)
            now = time.perf_counter()
            if last_done is not None:
                inst = 1.0 / max(now - last_done, 1e-6)
                self.fps = inst if self.fps is None else 0.9 * self.fps + 0.1 * inst
                self.model_ms = ms if self.model_ms is None else 0.9 * self.model_ms + 0.1 * ms
            last_done, last_id = now, fid
            self.status = "running"
            if self.mode == "map" and key not in HAS_POSE:
                self.note = "map mode needs SMALL, BASE or LARGE-1.1 (keys 1, 2, 4)"
            if pts is not None:
                self.hub.publish(pts, cols, pose, {
                    "model": name.split("/")[-1], "res": res, "mode": mode, "requested": self.mode,
                    "fps": round(self.fps or 0, 1), "ms": round(self.model_ms or ms),
                    "keyframes": self.n_keyframes if mode == "map" else 0, "note": self.note,
                }, chunk, path_point)
            with self.lock:
                self.result = (vis, fid, zones)


# ---------------------------------------------------------------------------
# Camera, GUI and main
# ---------------------------------------------------------------------------

def draw_hud(img: np.ndarray, lines: list[str], footer: str) -> None:
    font, scale, th = cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1
    pad, lh = 10, 24
    width = max(cv2.getTextSize(t, font, scale, th)[0][0] for t in lines) + 2 * pad
    box = img[:pad + lh * len(lines), :width]
    box[:] = (box * 0.35).astype(np.uint8)
    for i, t in enumerate(lines):
        cv2.putText(img, t, (pad, pad + 16 + i * lh), font, scale, (255, 255, 255), th, cv2.LINE_AA)
    (fw, fh), _ = cv2.getTextSize(footer, font, 0.5, 1)
    y0 = img.shape[0] - fh - 2 * pad
    strip = img[y0:, : fw + 2 * pad]
    strip[:] = (strip * 0.35).astype(np.uint8)
    cv2.putText(img, footer, (pad, img.shape[0] - pad), font, 0.5, (230, 230, 230), 1, cv2.LINE_AA)


MOTOR_BUTTON = (16, 16, 300, 76)  # x0, y0, x1, y1 in camera-image pixels


def draw_motor_button(img: np.ndarray, on: bool) -> None:
    """The camera window's MOTORS ON/OFF button: green while the belt motors are on."""
    x0, y0, x1, y1 = MOTOR_BUTTON
    cv2.rectangle(img, (x0, y0), (x1, y1), (0, 150, 0) if on else (70, 70, 70), -1)
    cv2.rectangle(img, (x0, y0), (x1, y1), (255, 255, 255), 2)
    text, font = ("MOTORS ON" if on else "MOTORS OFF"), cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), _ = cv2.getTextSize(text, font, 1.0, 2)
    cv2.putText(img, text, (x0 + (x1 - x0 - tw) // 2, y0 + (y1 - y0 + th) // 2), font, 1.0,
                (255, 255, 255), 2, cv2.LINE_AA)


SLIDER_X = (180, 560)       # the sliders' track ends, in camera-image pixels
SLIDER_PANEL = (8, 86, 940, 196)  # x0, y0, x1, y1: the darkened strip behind them


class Slider:
    """A horizontal slider drawn on the camera window: click or drag along it to set the value."""

    def __init__(self, label: str, lo: float, hi: float, step: float, value: float, y: int):
        self.label, self.lo, self.hi, self.step, self.y = label, lo, hi, step, y
        self.value = min(max(value, lo), hi)

    def hit(self, x: int, y: int) -> bool:
        return abs(y - self.y) <= 22 and SLIDER_X[0] - 20 <= x <= SLIDER_X[1] + 20

    def drag(self, x: int) -> None:
        x0, x1 = SLIDER_X
        frac = min(max((x - x0) / (x1 - x0), 0.0), 1.0)
        self.nudge(self.lo + round(frac * (self.hi - self.lo) / self.step) * self.step - self.value)

    def nudge(self, delta: float) -> None:
        self.value = round(min(max(self.value + delta, self.lo), self.hi), 6)

    def draw(self, img: np.ndarray, text: str) -> None:
        x0, x1 = SLIDER_X
        knob = int(x0 + (self.value - self.lo) / (self.hi - self.lo) * (x1 - x0))
        font = cv2.FONT_HERSHEY_SIMPLEX
        cv2.putText(img, self.label, (24, self.y + 9), font, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.line(img, (x0, self.y), (x1, self.y), (140, 140, 140), 6, cv2.LINE_AA)
        cv2.line(img, (x0, self.y), (knob, self.y), (0, 200, 255), 6, cv2.LINE_AA)
        cv2.circle(img, (knob, self.y), 13, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.putText(img, text, (x1 + 26, self.y + 9), font, 0.8, (255, 255, 255), 2, cv2.LINE_AA)


def draw_sliders(img: np.ndarray, sliders: list[tuple[Slider, str]]) -> None:
    x0, y0, x1, y1 = SLIDER_PANEL
    box = img[y0:y1, x0:x1]
    box[:] = (box * 0.35).astype(np.uint8)
    for slider, text in sliders:
        slider.draw(img, text)


def draw_zones(img: np.ndarray, zones: list[Zone], motors: list[str] | None = None,
               manual: set[int] | frozenset[int] = frozenset()) -> None:
    """Zone band outline, each zone's box and distance; alerting zones in thick red, and zones
    whose motor is on by hand (manual, indexes into ZONES) in thick green. With motors (with
    --belt: what each zone's motor is doing, e.g. "40%, 0.8 s"), red and hand-run zones show that
    on a third line; without, red zones show their closeness %."""
    h, w = img.shape[:2]
    y0, y1 = int(h * ZONE_BAND[0]), min(int(h * ZONE_BAND[1]), h - 1)  # keep the bottom edge on screen
    cv2.rectangle(img, (0, y0), (w - 1, y1), (255, 255, 0), 1)
    font = cv2.FONT_HERSHEY_SIMPLEX
    for i, z in enumerate(zones):
        x0, x1 = int(w * z.x0), int(w * z.x1) - 1
        by_hand = i in manual
        colour = (0, 200, 0) if by_hand else (0, 0, 255) if z.alert else (230, 230, 230)
        bold = by_hand or z.alert
        cv2.rectangle(img, (x0, y0), (x1, y1), colour, 3 if bold else 1)
        texts = [z.name, f"{z.near:.2f}{' m' if z.metres else ''}"]
        if motors is not None and bold:
            texts.append(motors[i])
        elif motors is None and z.alert:
            texts[1] += f"  {z.strength}%"
        for k, text in enumerate(texts):
            y = y1 - 10 - 24 * (len(texts) - 1 - k)
            cv2.putText(img, text, (x0 + 8, y), font, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, text, (x0 + 8, y), font, 0.6, colour, 2 if bold else 1, cv2.LINE_AA)


def zone_at(fx: float, fy: float, mirrored: bool) -> int | None:
    """The index in ZONES of the zone box at (fx, fy), as fractions of the displayed image's width
    and height, or None if that point isn't in one."""
    if not ZONE_BAND[0] <= fy <= ZONE_BAND[1]:
        return None
    if mirrored:
        fx = 1 - fx
    return next((i for i, (_, a, b) in enumerate(ZONES) if a <= fx < b), None)


def motor_label(belt: "Belt", i: int) -> str:
    """What zone i's motor is doing, for its box: "off", "40%, steady", "40%, 0.8 s" (a pulse
    every 0.8 s) or "40% by hand"."""
    p = belt.plans[i]
    if p is None:
        return "off"
    if i in belt.manual:
        return f"{p[0]}% by hand"
    return f"{p[0]}%, steady" if not p[1] else f"{p[0]}%, {p[1]:.1f} s"


def open_source(src: str, width: int, height: int, wait_s: float = 30) -> cv2.VideoCapture:
    if not src.isdigit():
        cap = cv2.VideoCapture(src)
        ok, _ = cap.read() if cap.isOpened() else (False, None)
    else:
        # Numeric sources are camera indices. Use the native backend for the host
        # platform instead of trying macOS AVFoundation on Windows or Linux.
        if sys.platform == "win32":
            backend = cv2.CAP_DSHOW
        elif sys.platform == "darwin":
            backend = cv2.CAP_AVFOUNDATION
        else:
            backend = cv2.CAP_V4L2

        # On first use macOS shows a camera permission dialog, but OpenCV fails immediately
        # instead of waiting for the answer. Keep retrying while the dialog is up.
        deadline, told = time.time() + wait_s, False
        while True:
            cap = cv2.VideoCapture(int(src), backend)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            ok, _ = cap.read() if cap.isOpened() else (False, None)
            if ok or time.time() > deadline:
                break
            cap.release()
            if not told:
                print("Waiting for camera access: click Allow if macOS asks "
                      f"(retrying for {wait_s:.0f} s)...", flush=True)
                told = True
            time.sleep(1)
    if not ok:
        raise SystemExit(
            f"Could not read from camera/source {src!r}.\n"
            "If this is the webcam: allow camera access for the app you ran this from "
            "(System Settings > Privacy & Security > Camera), then run it again."
        )
    return cap


def headless(args, engine: DepthEngine) -> None:
    """Process N frames with no windows and print timing, for testing without a camera."""
    cap = open_source(args.source, args.width, args.height)
    hub = Hub()
    worker = Worker(engine, hub, args.model, args.res, args.smooth, publish_3d=args.web)
    worker.mode = args.mode
    name = MODELS[args.model]
    metric = name in METRIC
    times, n_pts = [], []
    alerts, nearest = {z[0]: 0 for z in ZONES}, {z[0]: [] for z in ZONES}
    for i in range(args.headless):
        ok, bgr = cap.read()
        if not ok:
            break
        rgb = cv2.cvtColor(cv2.resize(bgr, (args.width, args.height), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
        t0 = time.perf_counter()
        x, colours = engine.prep(rgb, args.res)
        step = worker.map_step if args.mode == "map" and args.model in HAS_POSE else worker.live_step
        depth, pts, cols, pose, chunk, path_point = step(name, x, colours)
        engine.colourise(depth, args.smooth)
        for z in zone_states(depth, args.zone_metres if metric else args.zone_near, False, metric, args.zone_full):
            alerts[z.name] += z.alert
            nearest[z.name].append(z.near)
        if pts is not None:
            hub.publish(pts, cols, pose, {}, chunk, path_point)
            n_pts.append(len(pts))
        if i >= 5:
            times.append(time.perf_counter() - t0)
    payload = hub.snapshot(0, -1, 0)
    points_summary = f"{int(np.median(n_pts))} points/frame" if n_pts else "point cloud disabled"
    print(f"{name.split('/')[-1]} @ {args.res}px, 3D mode {args.mode}: median {np.median(times) * 1000:.1f} ms "
          f"= {1 / np.median(times):.1f} fps; {points_summary}; "
          f"{worker.n_keyframes} keyframes, {len(hub.chunks)} map chunks; payload {len(payload) / 1e6:.1f} MB")
    n = len(nearest[ZONES[0][0]])
    rule = f"{args.zone_metres:.2f} m (hfov {args.hfov:.0f}°)" if metric else f"{args.zone_near:.2f}x median depth"
    unit = (" m", "nearest") if metric else ("", "ratio")
    print(f"zones (alert < {rule}), alerts out of {n} frames: " + ", ".join(
        f"{k} {alerts[k]} ({unit[1]} {np.min(v):.2f}-{np.max(v):.2f}{unit[0]})" for k, v in nearest.items()))


def run_no_view(args, engine: DepthEngine, zone_config: dict, belt: Belt | None = None) -> None:
    """Run continuously without OpenCV windows and append triggered quadrant events."""
    if MODELS[args.model] not in METRIC:
        raise SystemExit(
            "Headless zone logging requires the metric model: "
            "use --model 5 and a calibrated --hfov."
        )

    cap = open_source(args.source, args.width, args.height)
    hub = Hub()
    worker = Worker(engine, hub, args.model, args.res, args.smooth, publish_3d=False)
    worker.mode = "live"
    worker.mirrored = args.mirror and args.source.isdigit()
    worker.zone_near, worker.zone_metres, worker.zone_full = args.zone_near, args.zone_metres, args.zone_full
    worker.belt = belt
    if belt is not None:
        belt.level = args.motor_strength
        belt.set_enabled(True)  # no window, so no button to turn them on
    worker.start()

    log_path = timestamped_log_path(zone_config["log_directory"])
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_file = log_path.open("a", newline="", encoding="utf-8")

    last_logged = {}
    last_status_print = 0.0
    print(
        f"Running headless; logging <= {zone_config['slightly_close_m']:.2f} m "
        f"events to {log_path}",
        flush=True,
    )
    try:
        while True:
            ok, bgr = cap.read()
            if not ok:
                if not args.source.isdigit():
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                print("camera stopped delivering frames", flush=True)
                break
            if bgr.shape[1] != args.width:
                bgr = cv2.resize(
                    bgr,
                    (args.width, round(bgr.shape[0] * args.width / bgr.shape[1])),
                    interpolation=cv2.INTER_AREA,
                )
            if worker.mirrored:
                bgr = cv2.flip(bgr, 1)
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            worker.submit(rgb)

            with worker.lock:
                result = worker.result
            if result is None:
                time.sleep(0.01)
                continue

            zones = result[2]
            now = time.monotonic()
            if now - last_status_print >= 5.0:
                distances = ", ".join(
                    f"{zone.name}={zone.near:.3f} m" for zone in zones
                )
                print(f"Nearest zone distances: {distances}", flush=True)
                last_status_print = now
            for zone in zones:
                band = distance_band(zone.near, zone_config) if zone.metres else None
                if band is None:
                    continue
                last_time = last_logged.get(zone.name)
                if (
                    last_time is not None
                    and now - last_time < zone_config["log_repeat_seconds"]
                ):
                    continue
                timestamp = datetime.now().isoformat(timespec="milliseconds")
                log_file.write(
                    f"{timestamp} | {zone.name} | {band} | {zone.near:.3f} m\n"
                )
                log_file.flush()
                last_logged[zone.name] = now
                print(
                    f"{timestamp} {zone.name} {band} {zone.near:.3f} m",
                    flush=True,
                )
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("Stopping headless detector.", flush=True)
    finally:
        worker.running = False
        cap.release()
        log_file.close()


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--source", default="0", help="camera index or video file (default: 0, the built-in camera)")
    p.add_argument("--model", default="2", choices=list(MODELS),
                   help="1 SMALL, 2 BASE, 3 MONO-LARGE, 4 LARGE-1.1, 5 METRIC-LARGE (metres)")
    p.add_argument("--hfov", type=float, default=FALLBACK_HFOV, metavar="DEG",
                   help="camera's horizontal field of view; sets the metric model's scale (default: %(default)s)")
    p.add_argument("--res", type=int, default=392, choices=RESOLUTIONS)
    p.add_argument("--mode", default="live", choices=["live", "map"], help="starting 3D mode")
    p.add_argument("--no-smooth", dest="smooth", action="store_false", help="start with smoothing off")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--no-mirror", dest="mirror", action="store_false", help="don't mirror the camera image")
    p.add_argument("--no-3d", dest="web", action="store_false", help="don't start the browser 3D view")
    p.add_argument("--no-browser", dest="open_browser", action="store_false", help="serve the 3D view but don't open a tab")
    p.add_argument("--port", type=int, default=8766)
    p.add_argument("--zone-near", type=float, default=0.5, metavar="F",
                   help="a belt zone alerts when its nearest part is closer than F x the frame's median depth")
    p.add_argument("--zone-metres", type=float, default=1.0, metavar="M",
                   help="with the metric model, a zone alerts when its nearest part is closer than M metres")
    p.add_argument("--zone-full", type=fraction, default=ZONE_FULL, metavar="F",
                   help="a red zone's closeness %% reaches 100 when its nearest part is at F x the alert "
                        "distance (default: %(default)s, so 0.3 m with --zone-metres 1.0)")
    p.add_argument("--no-zones", dest="zones", action="store_false", help="start with the belt zones hidden")
    p.add_argument("--headless", type=int, metavar="N", help="process N frames without windows and print timing")
    p.add_argument("--no-view", action="store_true", help="run without camera/depth windows")
    p.add_argument("--config", default="zone_config.json",
                   help="JSON file containing distance bands and event-log settings")
    p.add_argument("--belt", type=belt_address, metavar="HOST:PORT",
                   help="send zone alerts to tools/belt_gpio.py on the Pi, e.g. 127.0.0.1:8090 through the SSH tunnel")
    p.add_argument("--motor-strength", type=int, default=100, choices=range(101), metavar="PCT",
                   help="with --belt, every red zone's motor level, 0-100 (default: %(default)s); belt_gpio.py "
                        "turns it into a duty between its --min-duty and --max-duty. The Strength slider changes it")
    p.add_argument("--pulse-on", type=float, default=PULSE_ON, metavar="S",
                   help="with --belt, how long each motor pulse lasts, in seconds (default: %(default)s)")
    p.add_argument("--pulse-slow", type=float, default=PULSE_SLOW, metavar="S",
                   help="with --belt, seconds from one pulse to the next at the alert distance; closer, they come "
                        "more often (default: %(default)s)")
    p.add_argument("--pulse-solid", type=float, default=PULSE_SOLID, metavar="M",
                   help="with --belt and model 5, a red zone's motor runs steady at this many metres and closer "
                        "(default: %(default)s)")
    args = p.parse_args()
    if not 0 < args.pulse_on <= args.pulse_slow <= 60:
        p.error("need 0 < --pulse-on <= --pulse-slow <= 60 seconds")
    if args.pulse_solid < 0:
        p.error("--pulse-solid can't be negative")
    zone_config = load_zone_config(args.config)
    belt = None
    if args.belt and not args.headless:
        belt = Belt(args.belt, args.pulse_on, args.pulse_slow, args.pulse_solid)
        belt.start()

    device = "mps" if torch.backends.mps.is_available() else "cuda" if torch.cuda.is_available() else "cpu"
    engine = DepthEngine(device, args.hfov)
    print(f"loading {MODELS[args.model]} on {device}", flush=True)
    engine.model(MODELS[args.model])
    if args.no_view:
        return run_no_view(args, engine, zone_config, belt)
    if args.headless:
        return headless(args, engine)

    cap = open_source(args.source, args.width, args.height)
    hub = Hub()
    worker = Worker(engine, hub, args.model, args.res, args.smooth)
    worker.mode = args.mode
    mirror = args.mirror and args.source.isdigit()
    worker.zone_near, worker.zone_metres, worker.mirrored = args.zone_near, args.zone_metres, mirror
    worker.zone_full = args.zone_full
    worker.belt = belt
    worker.start()
    if args.web:
        serve(hub, args.port)
        url = f"http://127.0.0.1:{args.port}/"
        print(f"3D view: {url}", flush=True)
        if args.open_browser:
            webbrowser.open(url)
    cv2.namedWindow(CAM_WIN, cv2.WINDOW_NORMAL)
    cv2.namedWindow(DEPTH_WIN, cv2.WINDOW_NORMAL)
    placed = False
    depth_img, shown_id, zones = None, -1, []
    show_zones = args.zones
    last_log = time.perf_counter()
    footer = ("1-5 model  r res  s smooth  m 3D mode  c clear map  z zones  "
              + ("b motors  [ ] strength  click zone: by hand  " if belt is not None else "")
              + "- = distance  q quit")
    print("Keys" + __doc__.split("Keys")[1].split("Test without")[0].rstrip(), flush=True)

    # The camera window's controls: the MOTORS button and Strength (with --belt), and Distance.
    strength = Slider("Strength", 0, 100, 1, args.motor_strength, 118) if belt is not None else None
    distance = Slider("Distance", 0.1, 3.0, 0.05, args.zone_metres, 168)
    sliders = [s for s in (strength, distance) if s is not None]
    dragging: list[Slider] = []  # the slider under the held mouse button, if any

    def apply_sliders() -> None:
        worker.zone_metres = distance.value
        if belt is not None:
            belt.level = round(strength.value)

    frame_size = [0, 0]  # the camera window's image width and height, for clicks on the zones

    def mouse(event: int, x: int, y: int, *_) -> None:
        if event == cv2.EVENT_LBUTTONDOWN:
            x0, y0, x1, y1 = MOTOR_BUTTON
            if belt is not None and x0 <= x <= x1 and y0 <= y <= y1:
                belt.set_enabled(not belt.enabled)
                return
            dragging[:] = [s for s in sliders if s.hit(x, y)][:1]
            w, h = frame_size
            if belt is not None and show_zones and not dragging and w and h:
                i = zone_at(x / w, y / h, mirror)
                if i is not None:
                    belt.toggle_manual(i)
                    return
        elif event == cv2.EVENT_LBUTTONUP:
            dragging.clear()
        if dragging and event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_MOUSEMOVE):
            dragging[0].drag(x)
            apply_sliders()

    apply_sliders()
    cv2.setMouseCallback(CAM_WIN, mouse)

    while True:
        ok, bgr = cap.read()
        if not ok:
            if not args.source.isdigit():  # loop video files
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                continue
            print("camera stopped delivering frames")
            break
        if bgr.shape[1] != args.width:
            bgr = cv2.resize(bgr, (args.width, round(bgr.shape[0] * args.width / bgr.shape[1])), interpolation=cv2.INTER_AREA)
        if mirror:
            bgr = cv2.flip(bgr, 1)
        frame_size[:] = bgr.shape[1], bgr.shape[0]
        worker.submit(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))

        with worker.lock:
            result = worker.result
        if result is not None and result[1] != shown_id:
            depth_img = cv2.resize(result[0], (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_LINEAR)
            shown_id, zones = result[1], result[2]
        canvas = depth_img.copy() if depth_img is not None else np.zeros_like(bgr)
        metric = MODELS[worker.model_key] in METRIC
        if show_zones:
            motors = None if belt is None else [motor_label(belt, i) for i in range(len(ZONES))]
            manual = frozenset() if belt is None else frozenset(belt.manual)
            draw_zones(bgr, zones, motors, manual)
            draw_zones(canvas, zones, motors, manual)
        if belt is not None:
            draw_motor_button(bgr, belt.enabled)
        draw_sliders(bgr, [(s, f"{s.value:.0f}%" if s is strength
                            else f"{s.value:.2f} m" + ("" if metric else "  (model 5 only)")) for s in sliders])
        cv2.imshow(CAM_WIN, bgr)
        name = MODELS[worker.model_key].split("/")[-1]
        speed = (f"{worker.fps:.1f} fps   model {worker.model_ms:.0f} ms"
                 if worker.fps is not None and worker.status == "running" else worker.status)
        mode = (f"3D: map, {worker.n_keyframes} keyframes" if worker.mode == "map" else "3D: live frame")
        lines = [f"{name}   {worker.res} px   smoothing {'on' if worker.smooth else 'off'}", speed, mode]
        if metric:
            lines.append(f"metres, assuming a {engine.hfov:.0f}° field of view (--hfov)")
        if show_zones:
            threshold = worker.zone_metres if metric else worker.zone_near
            unit = " m" if metric else "x median depth"
            lines.append(f"zones: alert < {threshold:.2f}{unit}, " + (
                f"red pulses at {belt.level}%: every {belt.pulse_slow:g} s there, steady at "
                + (f"{belt.pulse_solid:.2f} m" if metric else f"{threshold * worker.zone_full:.2f}{unit}")
                if belt is not None
                else f"100% closeness at {threshold * worker.zone_full:.2f}{unit}"))
        if belt is not None:
            by_hand = ", ".join(ZONES[i][0] for i in sorted(belt.manual))
            lines.append(f"belt GPIO: {belt.status}, motors {'ON' if belt.enabled else 'OFF'}"
                         + (f", by hand: {by_hand}" if by_hand else ""))
        if worker.note:
            lines.append(worker.note)
        draw_hud(canvas, lines, footer)
        cv2.imshow(DEPTH_WIN, canvas)
        if time.perf_counter() - last_log > 5:
            alerting = ", ".join(f"{z.name} {z.strength}%" for z in zones if z.alert) or "none"
            dists = "; nearest: " + ", ".join(f"{z.name} {z.near:.2f} m" for z in zones) if zones and zones[0].metres else ""
            print(f"{name} {worker.res}px smoothing {'on' if worker.smooth else 'off'} {mode}: {speed}; "
                  f"zone alerts: {alerting}{dists}", flush=True)
            last_log = time.perf_counter()

        if not placed:  # put the windows next to each other once, then leave them where the user drags them
            w = bgr.shape[1] // 2
            for win, x in ((CAM_WIN, 0), (DEPTH_WIN, w + 12)):
                cv2.resizeWindow(win, w, bgr.shape[0] // 2)
                cv2.moveWindow(win, x, 40)
            placed = True

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if chr(key) in MODELS:
            worker.model_key = chr(key)
        elif key == ord("r"):
            worker.res = RESOLUTIONS[(RESOLUTIONS.index(worker.res) + 1) % len(RESOLUTIONS)]
        elif key == ord("s"):
            worker.smooth = not worker.smooth
            engine.reset_smoothing()
        elif key == ord("m"):
            hub.command({"toggle_mode": True})
        elif key == ord("c"):
            hub.command({"clear": True})
        elif key == ord("z"):
            show_zones = not show_zones
        elif key == ord("b") and belt is not None:
            belt.set_enabled(not belt.enabled)
        elif key in (ord("["), ord("]")) and strength is not None:
            strength.nudge(5 if key == ord("]") else -5)
            apply_sliders()
        elif key in (ord("-"), ord("=")):
            distance.nudge(0.05 if key == ord("=") else -0.05)
            apply_sliders()
        try:
            if any(cv2.getWindowProperty(w, cv2.WND_PROP_VISIBLE) < 1 for w in (CAM_WIN, DEPTH_WIN)):
                break
        except cv2.error:
            break

    worker.running = False
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
