#!/usr/bin/env python3
"""Legwork: head-driven full body estimation for WiVRn, sent to VRChat over OSC.

Reads head/controller poses from WiVRn (via the legwork-xr helper), estimates
hips, chest, knees and feet, and sends them to VRChat as OSC trackers.
Standing, walking and crouching are procedural; sitting and lying use poses
you can edit in the web UI (http://127.0.0.1:7341).

Coordinates inside this program are OpenXR stage space: meters, +Y up,
-Z forward, right handed. They are converted to Unity's space only when sent.
"""
import copy
import json
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
XR_HELPER = HERE / "xr" / "legwork-xr"
WEB_DIR = HERE / "web"
CONFIG_DIR = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "legwork"
SETTINGS_FILE = CONFIG_DIR / "settings.json"
POSES_FILE = CONFIG_DIR / "poses.json"
_WIVRN_JSON = "share/openxr/1/openxr_wivrn.json"
_WIVRN_CANDIDATES = [  # system Flatpak, user Flatpak, distro package, local build
    Path("/var/lib/flatpak/app/io.github.wivrn.wivrn/current/active/files") / _WIVRN_JSON,
    Path.home() / ".local/share/flatpak/app/io.github.wivrn.wivrn/current/active/files" / _WIVRN_JSON,
    Path("/usr") / _WIVRN_JSON,
    Path("/usr/local") / _WIVRN_JSON,
]
WIVRN_RUNTIME = next((p for p in _WIVRN_CANDIDATES if p.exists()), _WIVRN_CANDIDATES[0])
REF_EYE_HEIGHT = 1.60  # poses are authored for this eye height and scaled to yours

TRACKERS = ["hips", "chest", "left_foot", "right_foot", "left_knee", "right_knee"]   # set by poses
ARM_TRACKERS = ["left_elbow", "right_elbow"]                                         # from controllers
OUTPUTS = TRACKERS + ARM_TRACKERS
# VRChat accepts at most 8 OSC trackers
OSC_INDEX = {"hips": 1, "chest": 2, "left_foot": 3, "right_foot": 4, "left_knee": 5, "right_knee": 6,
             "left_elbow": 7, "right_elbow": 8}
CATEGORIES = {
    "sit_chair": "Sitting (chair)",
    "sit_floor": "Sitting (floor)",
    "sit_bed": "Sitting up in bed",
    "lay_back": "Lay on back",
    "lay_stomach": "Lay on stomach",
    "lay_side": "Lay sideways",
}

# ----------------------------------------------------------------------------- math
# Vectors are 3-tuples, quaternions are (x, y, z, w).

def add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def mul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def length(a): return math.sqrt(dot(a, a))
def lerp(a, b, t): return add(a, mul(sub(b, a), t))
def flat(a): return (a[0], 0.0, a[2])


def norm(a, fallback=(0.0, 0.0, -1.0)):
    n = length(a)
    return mul(a, 1.0 / n) if n > 1e-6 else fallback


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def qconj(q): return (-q[0], -q[1], -q[2], q[3])


def qnorm(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q) if n > 1e-9 else (0.0, 0.0, 0.0, 1.0)


def qrot(q, v):
    return qmul(qmul(q, (v[0], v[1], v[2], 0.0)), qconj(q))[:3]


def qaxis(axis, angle):
    s = math.sin(angle / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2))


def qyaw(yaw): return qaxis((0, 1, 0), yaw)


def qeuler(pitch, yaw, roll):
    """Degrees. Applied roll (Z) first, then pitch (X), then yaw (Y)."""
    r = math.radians
    return qmul(qaxis((0, 1, 0), r(yaw)), qmul(qaxis((1, 0, 0), r(pitch)), qaxis((0, 0, 1), r(roll))))


def qslerp(a, b, t):
    d = sum(x * y for x, y in zip(a, b))
    if d < 0:
        b, d = tuple(-c for c in b), -d
    if d > 0.9995:
        return qnorm(tuple(x + (y - x) * t for x, y in zip(a, b)))
    th = math.acos(min(1.0, d))
    s = math.sin(th)
    wa, wb = math.sin((1 - t) * th) / s, math.sin(t * th) / s
    return tuple(wa * x + wb * y for x, y in zip(a, b))


def pose_mul(a, b):
    """Compose poses (p, q): b expressed in a's frame -> outer frame."""
    return add(qrot(a[1], b[0]), a[0]), qnorm(qmul(a[1], b[1]))


def pose_inv(a):
    qi = qconj(a[1])
    return mul(qrot(qi, a[0]), -1.0), qi


IDENTITY_POSE = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def find_libmonado(runtime_json):
    """libmonado ships next to the runtime library (WiVRn: libmonado_wivrn.so)."""
    if os.environ.get("LEGWORK_LIBMONADO"):
        return os.environ["LEGWORK_LIBMONADO"]
    dirs = []
    try:
        rt = Path(runtime_json)
        lib = json.loads(rt.read_text())["runtime"]["library_path"]
        dirs.append(Path(os.path.normpath(rt.parent / lib)).parent)
    except (OSError, ValueError, KeyError, TypeError):
        pass
    dirs += [Path("/usr/lib"), Path("/usr/local/lib"), Path("/usr/lib64")]
    for d in dirs:
        for name in ("libmonado_wivrn.so", "libmonado.so"):
            if (d / name).exists():
                return str(d / name)
    return ""


def qlook(forward, up):
    """Rotation whose -Z points along forward and +Y roughly along up."""
    f = norm(forward)
    r = norm(cross(f, up), (1.0, 0.0, 0.0))
    u = cross(r, f)
    # columns: x=r, y=u, z=-f
    m00, m01, m02 = r[0], u[0], -f[0]
    m10, m11, m12 = r[1], u[1], -f[1]
    m20, m21, m22 = r[2], u[2], -f[2]
    tr = m00 + m11 + m22
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s)
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2
        q = (0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s)
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2
        q = ((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s)
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2
        q = ((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s)
    return qnorm(q)


def yaw_of(v):
    """Yaw angle (radians) of a direction; 0 = -Z, positive = turning left."""
    return math.atan2(-v[0], -v[2])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def to_unity(pos, q):
    """OpenXR (right handed, -Z forward) -> Unity (left handed, +Z forward).
    Returns position and Unity Euler angles in degrees (Z, X, Y order)."""
    p = (pos[0], pos[1], -pos[2])
    x, y, z, w = -q[0], -q[1], q[2], q[3]
    m12 = 2 * (y * z - w * x)
    m02 = 2 * (x * z + w * y)
    m22 = 1 - 2 * (x * x + y * y)
    m10 = 2 * (x * y + w * z)
    m11 = 1 - 2 * (x * x + z * z)
    m00 = 1 - 2 * (y * y + z * z)
    m01 = 2 * (x * y - w * z)
    sx = max(-1.0, min(1.0, -m12))
    ex = math.degrees(math.asin(sx))
    if abs(sx) > 0.99999:
        # Pointing straight up/down (gimbal lock): yaw and roll can't be told apart, so
        # put the whole turn into yaw. Reading them separately here gives a random split
        # (this twisted the feet 90 degrees when lying on your back).
        ez = 0.0
        ey = math.degrees(math.atan2(m01, m00) if sx > 0 else math.atan2(-m01, m00))
    else:
        ey = math.degrees(math.atan2(m02, m22))
        ez = math.degrees(math.atan2(m10, m11))
    return p, (ex, ey, ez)

# ----------------------------------------------------------------------------- poses

def T(x, y, z, pitch=0.0, yaw=0.0, roll=0.0, anchor="head", follow=False):
    return {"x": x, "y": y, "z": z, "pitch": pitch, "yaw": yaw, "roll": roll, "anchor": anchor, "follow": follow}


ANCHORS = ("head", "floor", "surface")

# Offsets for an eye height of 1.60 m. x = your right, y = up, z = forward
# (for lying poses z points from your head toward your feet).
# "anchor" says what y is measured from:
#   head    - relative to your head
#   floor   - height above the floor
#   surface - height above the chair seat (sitting) or bed (lying); calibrate
#             these with a controller, otherwise they are estimated from your head.
# Lay sideways is authored lying on your RIGHT side; the left side is mirrored.
DEFAULT_POSES = {
    "sit_chair": {"name": "Sit in Chair", "category": "sit_chair", "trackers": {
        "hips": T(0.0, 0.11, -0.10, anchor="surface"),
        "chest": T(0.0, -0.34, -0.04, follow=True),
        "left_knee": T(-0.11, 0.12, 0.38, anchor="surface"),
        "right_knee": T(0.11, 0.12, 0.38, anchor="surface"),
        "left_foot": T(-0.12, 0.07, 0.42, anchor="floor"),
        "right_foot": T(0.12, 0.07, 0.42, anchor="floor"),
    }},
    "sit_bed": {"name": "Sit in Bed (legs out)", "category": "sit_bed", "trackers": {
        "hips": T(0.0, 0.10, -0.08, anchor="surface"),
        "chest": T(0.0, -0.34, -0.03, follow=True),
        "left_knee": T(-0.11, 0.16, 0.32, anchor="surface"),
        "right_knee": T(0.11, 0.16, 0.32, anchor="surface"),
        "left_foot": T(-0.13, 0.08, 0.70, pitch=75, yaw=8, anchor="surface"),    # toes up, falling out a bit
        "right_foot": T(0.13, 0.08, 0.70, pitch=75, yaw=-8, anchor="surface"),
    }},
    "sit_floor": {"name": "Sit Cross-Legged", "category": "sit_floor", "trackers": {
        "hips": T(0.0, 0.14, -0.06, anchor="floor"),
        "chest": T(0.0, -0.34, -0.03, follow=True),
        "left_knee": T(-0.30, 0.16, 0.22, yaw=35, anchor="floor"),
        "right_knee": T(0.30, 0.16, 0.22, yaw=-35, anchor="floor"),
        "left_foot": T(0.12, 0.07, 0.24, yaw=-70, roll=-30, anchor="floor"),
        "right_foot": T(-0.12, 0.10, 0.30, yaw=70, roll=30, anchor="floor"),
    }},
    "lay_back": {"name": "Lay on Back", "category": "lay_back", "trackers": {
        "hips": T(0.0, 0.10, 0.68, pitch=90, anchor="surface"),
        "chest": T(0.0, -0.04, 0.36, pitch=90, follow=True),
        "left_knee": T(-0.10, 0.20, 1.10, pitch=90, anchor="surface"),
        "right_knee": T(0.10, 0.20, 1.10, pitch=90, anchor="surface"),
        "left_foot": T(-0.12, 0.08, 1.48, pitch=90, anchor="surface"),
        "right_foot": T(0.12, 0.08, 1.48, pitch=90, anchor="surface"),
    }},
    "lay_stomach": {"name": "Lay on Stomach", "category": "lay_stomach", "trackers": {
        "hips": T(0.0, 0.12, 0.68, pitch=-90, yaw=180, anchor="surface"),
        "chest": T(0.0, -0.06, 0.36, pitch=-90, yaw=180, follow=True),
        "left_knee": T(0.10, 0.03, 1.10, pitch=-90, yaw=180, anchor="surface"),
        "right_knee": T(-0.10, 0.03, 1.10, pitch=-90, yaw=180, anchor="surface"),
        "left_foot": T(0.12, 0.12, 1.48, pitch=-60, yaw=180, anchor="surface"),
        "right_foot": T(-0.12, 0.12, 1.48, pitch=-60, yaw=180, anchor="surface"),
    }},
    "lay_side": {"name": "Lay Sideways", "category": "lay_side", "trackers": {
        "hips": T(0.0, 0.17, 0.66, yaw=-90, roll=-90, anchor="surface"),
        "chest": T(0.04, -0.03, 0.35, yaw=-90, roll=-90, follow=True),
        "left_knee": T(0.30, 0.24, 1.00, yaw=-90, roll=-90, anchor="surface"),
        "right_knee": T(0.24, 0.08, 1.04, yaw=-90, roll=-90, anchor="surface"),
        "left_foot": T(0.02, 0.16, 1.38, yaw=-90, roll=-90, anchor="surface"),
        "right_foot": T(-0.02, 0.06, 1.42, yaw=-90, roll=-90, anchor="surface"),
    }},
}

# Lying on your back with one knee up: foot flat on the bed near your bottom, the other
# leg resting straight with the foot falling outward. Built from leg lengths for a 1.60 m
# eye height (thigh = shin = 0.42 m): the raised knee sits on the hip-knee-ankle triangle.
DEFAULT_POSES["lay_back_knee_up"] = {"name": "Lay on Back - Right Knee Up", "category": "lay_back", "trackers": {
    "hips": T(0.0, 0.10, 0.68, pitch=90, anchor="surface"),
    "chest": T(0.0, -0.04, 0.36, pitch=90, follow=True),
    "right_knee": T(0.13, 0.43, 0.95, pitch=45, roll=153.7, anchor="surface"),   # kneecap up, toward the feet
    "right_foot": T(0.13, 0.08, 1.20, anchor="surface"),                         # sole flat on the bed
    "left_knee": T(-0.11, 0.14, 1.10, pitch=90, anchor="surface"),               # resting, soft bend
    "left_foot": T(-0.15, 0.08, 1.51, pitch=55, yaw=90, roll=90, anchor="surface"),  # toes up, falling 35 deg out
}}

# How far your eyes are above the surface you sit/lie on (eye height 1.60 m),
# used when the chair/bed is not calibrated or you are on a different surface.
EYES_ABOVE_SURFACE = {"sit_chair": 0.76, "sit_floor": 0.74, "sit_bed": 0.76, "lay_back": 0.18, "lay_stomach": 0.13, "lay_side": 0.20}
CONTROLLER_REST_HEIGHT = 0.035  # controller tracking point above the surface it rests on

DEFAULT_SETTINGS = {
    "eye_height": 1.60,
    "auto_height": True,
    "floor_offset": 0.0,
    "chair_height": None,           # meters above floor, set with a controller
    "bed_height": None,
    "mode": "auto",                 # "standing", "bed", "auto", "stand" (always), or a pose id
    "category_pose": {c: c for c in CATEGORIES},
    "enabled": {t: True for t in OUTPUTS},
    "osc_host": "127.0.0.1",
    "osc_port": 9000,
    "send_head_alignment": True,
    "auto_sit": True,
    "auto_lay": True,
    "room_ref": None,               # playspace offset that defines the room frame (set automatically)
    # body measurements in cm (girths measured around the body); None = estimate from height
    "body": {"height": None, "buttocks": None, "hips": None, "thighs": None, "chest": None, "shoulders": None},
}

# Girths of the body the default poses were made for (stature 1.71 m), in cm. Your own
# measurements are compared to these, scaled to your height.
REF_STATURE = 1.71
REF_GIRTH = {"buttocks": 95.0, "thighs": 55.0, "chest": 90.0, "shoulders": 110.0}
GIRTH_RANGE = {"buttocks": (55, 160), "hips": (50, 160), "thighs": (30, 90), "chest": (55, 150), "shoulders": (70, 160)}


def mirror_tracker_name(name):
    return name.replace("left", "@").replace("right", "left").replace("@", "right")


def mirror_pose(trackers):
    """Mirror a pose left<->right (used for lying on the left side)."""
    out = {}
    for name, t in trackers.items():
        m = dict(t)
        m["x"] = -t["x"]
        m["yaw"] = -t["yaw"]
        m["roll"] = -t["roll"]
        out[mirror_tracker_name(name)] = m
    return out

DEFAULT_POSES["lay_back_knee_up_left"] = {"name": "Lay on Back - Left Knee Up", "category": "lay_back",
                                          "trackers": mirror_pose(DEFAULT_POSES["lay_back_knee_up"]["trackers"])}

# ----------------------------------------------------------------------------- storage

class Store:
    def __init__(self):
        self.lock = threading.RLock()
        CONFIG_DIR.mkdir(parents=True, exist_ok=True)
        self.settings = copy.deepcopy(DEFAULT_SETTINGS)
        self.settings.update(self._load(SETTINGS_FILE, {}))
        for k in ("category_pose", "enabled", "body"):
            merged = copy.deepcopy(DEFAULT_SETTINGS[k])
            merged.update(self.settings.get(k) or {})
            self.settings[k] = merged
        self.poses = {k: dict(copy.deepcopy(v), builtin=True) for k, v in DEFAULT_POSES.items()}
        for pid, p in self._load(POSES_FILE, {}).items():
            if isinstance(p, dict) and p.get("category") in CATEGORIES and isinstance(p.get("trackers"), dict):
                p["builtin"] = pid in DEFAULT_POSES
                if p["builtin"] and not p.get("edited"):
                    continue  # untouched default: use the current (possibly improved) default
                self.poses[pid] = p
        for pid, p in self.poses.items():  # fill in any missing trackers / fields
            for t in TRACKERS:
                base = DEFAULT_POSES.get(p["category"], DEFAULT_POSES["sit_chair"])["trackers"][t]
                p["trackers"].setdefault(t, copy.deepcopy(base))
                tr = p["trackers"][t]
                if "anchor" not in tr and "floor" in tr:  # older format
                    tr["anchor"] = "floor" if tr["floor"] else "head"
                tr.pop("floor", None)
                for k, v in base.items():
                    tr.setdefault(k, v)

    @staticmethod
    def _load(path, default):
        try:
            return json.loads(path.read_text())
        except (OSError, ValueError):
            return default

    @staticmethod
    def _write(path, data):
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(data, indent=2))
        tmp.replace(path)

    def save_settings(self):
        with self.lock:
            self._write(SETTINGS_FILE, self.settings)

    def save_poses(self):
        with self.lock:
            self._write(POSES_FILE, self.poses)

# ----------------------------------------------------------------------------- estimator

class Foot:
    def __init__(self, pos, yaw):
        self.pos = pos
        self.yaw = yaw
        self.step_from = pos
        self.step_to = pos
        self.yaw_from = yaw
        self.yaw_to = yaw
        self.t = 1.0  # step progress; 1 = planted

    @property
    def stepping(self):
        return self.t < 1.0


class Estimator:
    STEP_TIME = 0.28
    BLEND_TIME = 0.5

    def __init__(self, store):
        self.store = store
        self.body_yaw = None
        self.feet = None
        self.prev_head = None
        self.head_vel = (0.0, 0.0, 0.0)
        self.state = "stand"         # stand / sit_chair / sit_floor / lay_back / lay_stomach / lay_side
        self.side_left = False       # lying on the left side
        self.candidate = None
        self.candidate_since = 0.0
        self.still_since = None
        self.anchor = None           # (origin, frame_yaw, head_y) captured when a pose starts
        self.anchor_key = None
        self.blend_from = None
        self.blend_start = 0.0
        self.last_out = None
        self.last_source = None
        self.preview_pose = None     # pose id forced by the editor
        self.surface = None          # seat/bed height used by the current pose
        self.recline = 0.0           # how far you are propped up when lying (degrees)
        self.frame = None            # last pose frame, for placing trackers with a controller
        self.freeze = None           # {"pid", "mirrored", "fr", "until"}: body locked in the room
        self.look_since = None       # when you started looking away from your body direction
        self.stance_until = 0.0      # calibration stance: stand straight under the head until then
        self.sit_feet = None         # where your feet were planted when you sat down
        self.seen_tall = False       # have we seen you standing up since starting
        self.now = 0.0

    # -- helpers ------------------------------------------------------------
    def body(self):
        """Your measurements (cm), only the plausible ones."""
        b = self.store.settings.get("body") or {}
        out = {}
        for k, (lo, hi) in GIRTH_RANGE.items():
            try:
                v = float(b.get(k))
            except (TypeError, ValueError):
                continue
            if lo <= v <= hi:
                out[k] = v
        try:
            h = float(b.get("height"))
            if 120 <= h <= 230:
                out["height"] = h
        except (TypeError, ValueError):
            pass
        return out

    def dims(self):
        e = max(1.0, float(self.store.settings["eye_height"]))
        b = self.body()
        s = b["height"] / 100.0 if "height" in b else e / 0.936  # stature
        k = s / REF_STATURE                       # reference body scaled to your height
        d = {
            "eye": e, "scale": e / REF_EYE_HEIGHT, "stature": s,
            "pelvis": 0.53 * s, "chest": 0.72 * s, "ankle": 0.045 * s,
            "thigh": 0.245 * s, "shin": 0.245 * s, "hip_w": 0.055 * s, "stance": 0.075 * s,
            "neck_std": e - 0.10 * s,
            "shoulder_w": 0.095 * s, "upper_arm": 0.186 * s, "forearm": 0.16 * s,
            "chest_f": 1.0,     # how far the chest sticks out, relative to the default body
            "hips_dy": {},      # lying: how much lower/higher your hips sit than the default body's
        }
        seat = max(b.get("buttocks", 0.0), b.get("hips", 0.0)) or None
        if seat:
            # hip joints are about a fifth of the seat girth apart; pelvis is ~1.3x wider than deep
            d["hip_w"] = 0.099 * seat / 100.0
            d["stance"] = d["hip_w"] * 1.36
            ref = REF_GIRTH["buttocks"] * k
            depth, ref_depth = seat / 357.5, ref / 357.5     # girth / (2.75 * 1.3), in m
            width, ref_width = seat / 275.0, ref / 275.0
            d["hips_dy"] = {"lay_back": 0.45 * (depth - ref_depth), "lay_stomach": 0.45 * (depth - ref_depth),
                            "lay_side": 0.5 * (width - ref_width)}
        if "shoulders" in b:
            d["shoulder_w"] = 0.147 * b["shoulders"] / 100.0
        if "chest" in b:
            d["chest_f"] = max(0.5, min(1.6, b["chest"] / (REF_GIRTH["chest"] * k)))
        return d

    def floor(self):
        return float(self.store.settings.get("floor_offset", 0.0))

    # -- state detection ----------------------------------------------------
    def detect(self, now, head_p, head_q, d):
        s = self.store.settings
        mode = s.get("mode", "auto")
        if self.preview_pose and self.preview_pose in self.store.poses:
            return "pose:" + self.preview_pose
        if mode not in ("auto", "standing", "bed"):
            if mode == "stand":
                return "stand"
            if mode in self.store.poses:
                return "pose:" + mode
            mode = "auto"
        up = qrot(head_q, (0, 1, 0))
        fwd = qrot(head_q, (0, 0, -1))
        right = qrot(head_q, (1, 0, 0))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up[1]))))
        rel = (head_p[1] - self.floor()) / d["eye"]
        hspeed = length(flat(self.head_vel))

        raw = "stand"
        lying_now = self.state.startswith("lay")
        sitting_now = self.state.startswith("sit")
        if hspeed > 0.25:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        still = self.still_since is not None and now - self.still_since > 1.2
        # propped up on your back (pillows, sitting back in bed): head tilted back, face up
        reclined = s.get("auto_lay", True) and fwd[1] > 0.5 and tilt > 30 and rel < 0.8
        sat_back = self.sat_back(head_p, rel, d)
        if rel > 0.92 and tilt < 30:
            self.seen_tall = True
        if mode == "bed":
            # in bed: lying (by how your head is turned) or sitting up; standing only if you get up
            if rel > 0.88 and tilt < 40:
                raw = "stand"
            elif fwd[1] > 0.5 and tilt > 30:
                raw = "lay_back"
            elif tilt > 50 or (lying_now and tilt > 35):
                raw = ("lay_back" if fwd[1] > 0.55 else "lay_stomach" if fwd[1] < -0.55 else
                       "lay_side_left" if right[1] > 0 else "lay_side_right")
            else:
                raw = "sit_bed"
        elif mode == "standing":
            # on your feet: lowering yourself while moving back over a seat sits you down at
            # once; crouching or bending forward (head over or past your feet) doesn't
            if s.get("auto_lay", True) and tilt > 55 and rel < 0.45:
                raw = ("lay_back" if fwd[1] > 0.55 else "lay_stomach" if fwd[1] < -0.55 else
                       "lay_side_left" if right[1] > 0 else "lay_side_right")
            elif rel < 0.45 and (still or sitting_now):
                raw = "sit_floor"
            elif sitting_now and self.state != "sit_floor":
                rising = self.head_vel[1] > 0.25
                raw = "stand" if rel > 0.90 or (rising and rel > 0.84) else "sit_chair"
            elif sat_back or (rel < 0.80 and still and not self.seen_tall):
                raw = "sit_chair"   # (low and still only counts if you haven't stood up yet)
        elif reclined and not (tilt > 55 and rel < 0.75):
            raw = "lay_back"
        elif s.get("auto_lay", True) and ((tilt > 55 and rel < 0.75) or (lying_now and tilt > 35 and rel < 0.85)):
            if fwd[1] > 0.55:
                raw = "lay_back"
            elif fwd[1] < -0.55:
                raw = "lay_stomach"
            else:
                raw = "lay_side_left" if right[1] > 0 else "lay_side_right"
        elif s.get("auto_sit", True) and tilt < 50:
            if rel < 0.42 and (still or sitting_now):
                raw = "sit_floor"
            elif sat_back or (rel < 0.80 and (still or (sitting_now and rel < 0.86 and hspeed < 0.6))):
                raw = "sit_chair"

        # debounce changes so a quick head movement does not flip the body
        current = self.state + ("_left" if self.state == "lay_side" and self.side_left else
                                "_right" if self.state == "lay_side" else "")
        if raw != current:
            if self.candidate != raw:
                self.candidate, self.candidate_since = raw, now
            hold = 0.7 if raw.startswith("lay") and current.startswith("lay") else 0.35
            if raw == "sit_chair" and sat_back and current == "stand":
                hold = 0.12  # sitting back onto a seat: react right away
            if raw == "stand" and current == "sit_chair":
                hold = 0.15
            if reclined and raw == "lay_back" and not lying_now:
                hold = 1.0  # don't lie you down just for glancing at the ceiling
            if now - self.candidate_since >= hold:
                self.state = "lay_side" if raw.startswith("lay_side") else raw
                self.side_left = raw == "lay_side_left"
                self.candidate = None
        else:
            self.candidate = None
        if self.state == "stand":
            return "stand"
        pid = s["category_pose"].get(self.state, self.state)
        if pid not in self.store.poses:
            pid = self.state
        return "pose:" + pid

    def sat_back(self, head_p, rel, d):
        """Standing -> sitting: your head is clearly lower than standing AND has moved back
        behind where your feet are planted (you sat back onto something). Crouching keeps
        your head over your feet; bending down moves it in front of them."""
        if self.state != "stand" or not self.feet or rel > 0.86:
            return False
        yq = qyaw(self.body_yaw or 0.0)
        fwd = qrot(yq, (0.0, 0.0, -1.0))
        feet = lerp(flat(self.feet[0].pos), flat(self.feet[1].pos), 0.5)
        behind = dot(sub(feet, flat(head_p)), fwd)      # > 0: feet are in front of your head
        # standing, your eyes are ~9 cm in front of your feet; sitting back puts them behind
        return behind > 0.02 * d["scale"]

    # -- procedural standing ------------------------------------------------
    def update_yaw(self, dt, head_p, head_q, hands):
        fwd = qrot(head_q, (0, 0, -1))
        up = qrot(head_q, (0, 1, 0))
        # when looking straight down, the top of the head points forward
        heading = flat(fwd) if length(flat(fwd)) > 0.3 else flat(mul(up, -1 if fwd[1] > 0 else 1))
        target = yaw_of(norm(heading))
        if len(hands) == 2:
            mid = lerp(hands[0], hands[1], 0.5)
            to_hands = flat(sub(mid, head_p))
            if length(to_hands) > 0.15:
                a = target
                b = yaw_of(norm(to_hands))
                if abs(wrap(b - a)) < math.radians(100):
                    target = a + wrap(b - a) * 0.5
        if self.body_yaw is None:
            self.body_yaw = target
            return
        diff = wrap(target - self.body_yaw)
        dead = math.radians(40)
        if abs(diff) > dead:
            self.body_yaw += diff - math.copysign(dead, diff)
            diff = math.copysign(dead, diff)
        # glancing sideways doesn't turn the body; only keep looking one way for 1.5 s
        if abs(diff) < math.radians(8):
            self.look_since = None
        elif self.look_since is None:
            self.look_since = self.now
        if self.look_since is not None and self.now - self.look_since > 1.5:
            self.body_yaw = wrap(self.body_yaw + diff * min(1.0, 1.5 * dt))

    def solve_knee(self, hip, ankle, fwd, d):
        return self.two_bone(hip, ankle, fwd, d["thigh"], d["shin"])

    @staticmethod
    def two_bone(hip, ankle, fwd, l1, l2):
        v = sub(ankle, hip)
        dist = max(1e-4, min(length(v), (l1 + l2) * 0.999))
        direc = norm(v, (0, -1, 0))
        a = (l1 * l1 - l2 * l2 + dist * dist) / (2 * dist)
        h = math.sqrt(max(0.0, l1 * l1 - a * a))
        bend = norm(sub(fwd, mul(direc, dot(fwd, direc))), fwd)
        knee = add(add(hip, mul(direc, a)), mul(bend, h))
        return knee, bend

    def standing(self, dt, head_p, head_q, hands, d):
        self.update_yaw(dt, head_p, head_q, hands)
        yq = qyaw(self.body_yaw)
        fwd = qrot(yq, (0, 0, -1))
        right = qrot(yq, (1, 0, 0))
        floor = self.floor()

        neck = add(add(head_p, qrot(head_q, (0, -0.05 * d["scale"], 0.09 * d["scale"]))), (0, -0.10 * d["scale"], 0))
        torso = d["neck_std"] - d["pelvis"]
        drop = max(0.0, (d["neck_std"] + floor) - neck[1])
        hips_y = max(floor + 0.15, (d["pelvis"] + floor) - drop * 0.85)
        gap = max(0.05, min(torso, neck[1] - hips_y))
        back = math.sqrt(max(0.0, torso * torso - gap * gap))
        hips = (neck[0] - fwd[0] * back, hips_y, neck[2] - fwd[2] * back)
        lean = math.atan2(back, gap)
        hips_q = qmul(yq, qaxis((1, 0, 0), -lean * 0.6))
        spine = norm(sub(neck, hips), (0, 1, 0))
        chest = add(add(hips, mul(spine, d["chest"] - d["pelvis"])), mul(fwd, 0.07 * d["scale"] * d["chest_f"]))
        chest_q = qmul(yq, qaxis((1, 0, 0), -lean))

        # feet: planted until the body moves away, then step
        support = flat(lerp(hips, neck, 0.5))
        targets = [add(support, mul(right, -d["stance"])), add(support, mul(right, d["stance"]))]
        if self.feet is None or length(sub(flat(self.feet[0].pos), targets[0])) > 1.5:
            self.feet = [Foot(t, self.body_yaw) for t in targets]
        predict = mul(flat(self.head_vel), 0.18)
        # lowering yourself (to sit or crouch): feet stay planted instead of chasing your head
        lowering = drop > 0.05 * d["scale"] or self.head_vel[1] < -0.2
        far = max(length(sub(flat(f.pos), tg)) for f, tg in zip(self.feet, targets)) > 0.55 * d["scale"]
        if not any(f.stepping for f in self.feet) and (not lowering or far):
            errs = [length(sub(flat(f.pos), t)) + abs(wrap(f.yaw - self.body_yaw)) * 0.25
                    for f, t in zip(self.feet, targets)]
            i = 0 if errs[0] >= errs[1] else 1
            if errs[i] > 0.14 * d["scale"] or abs(wrap(self.feet[i].yaw - self.body_yaw)) > math.radians(30):
                f = self.feet[i]
                f.step_from, f.step_to = flat(f.pos), add(targets[i], predict)
                f.yaw_from, f.yaw_to = f.yaw, self.body_yaw
                f.t = 0.0
        out = {}
        for i, (f, side) in enumerate(zip(self.feet, (-1, 1))):
            if f.stepping:
                f.t = min(1.0, f.t + dt / self.STEP_TIME)
                e = f.t * f.t * (3 - 2 * f.t)
                f.pos = lerp(f.step_from, f.step_to, e)
                f.yaw = f.yaw_from + wrap(f.yaw_to - f.yaw_from) * e
                lift = math.sin(math.pi * f.t) * 0.07 * d["scale"]
            else:
                lift = 0.0
            ankle = (f.pos[0], floor + d["ankle"] + lift, f.pos[2])
            foot_q = qyaw(f.yaw)
            hip_joint = add(add(hips, mul(right, side * d["hip_w"])), (0, -0.05 * d["scale"], 0))
            foot_fwd = qrot(foot_q, (0, 0, -1))
            knee, bend = self.solve_knee(hip_joint, ankle, norm(add(fwd, foot_fwd)), d)
            knee_q = qlook(bend, sub(hip_joint, knee))
            name = "left" if side < 0 else "right"
            out[name + "_foot"] = (ankle, foot_q)
            out[name + "_knee"] = (add(knee, mul(bend, 0.05 * d["scale"])), knee_q)
        out["hips"] = (hips, hips_q)
        out["chest"] = (chest, chest_q)
        return out

    # -- custom poses -------------------------------------------------------
    def pose_frame_yaw(self, category, head_q):
        up = qrot(head_q, (0, 1, 0))
        fwd = qrot(head_q, (0, 0, -1))
        if category.startswith("lay"):
            to_feet = flat(mul(up, -1))
            if category == "lay_back":
                # on your back the face and the chin both point toward the feet; adding the face
                # direction keeps this stable when you are propped up or sitting up in bed
                to_feet = add(to_feet, flat(fwd))
            if length(to_feet) < 0.2:  # can't tell: fall back to body yaw
                return self.body_yaw if self.body_yaw is not None else yaw_of(norm(flat(fwd)))
            return yaw_of(norm(to_feet))
        if self.body_yaw is not None:
            return self.body_yaw
        return yaw_of(norm(flat(fwd)))

    def surface_height(self, category, head_y, d):
        """Height of the seat/bed you are on: the calibrated chair height when sitting and
        bed height when lying. Only if your head is below that surface (you are on the
        floor) or it isn't calibrated is it estimated from your head."""
        floor = self.floor()
        s = self.store.settings
        if category == "sit_floor":
            # cross-legged: on the floor, unless your head is too high for that, then on the bed
            seat = head_y - EYES_ABOVE_SURFACE["sit_floor"] * d["scale"]
            if seat < floor + 0.20:
                return floor
            bed = s.get("bed_height")
            if bed is not None and head_y > floor + float(bed) + 0.30:
                return floor + float(bed)
            return seat
        est = max(floor, head_y - EYES_ABOVE_SURFACE.get(category, 0.5) * d["scale"])
        cal = s.get("chair_height") if category == "sit_chair" else s.get("bed_height")
        if cal is not None:
            cal = floor + float(cal)
            if head_y > cal + 0.02:
                return cal
        return est

    def posed(self, dt, pid, head_p, head_q, hands, d):
        pose = self.store.poses[pid]
        category = pose["category"]
        lying = category.startswith("lay")
        # seated legs keep facing the way your body faces (head + hands), even when you turn;
        # for lying poses this is only a fallback direction
        self.update_yaw(dt, head_p, head_q, hands)
        trackers = pose["trackers"]
        fz = self.freeze
        if fz and fz["pid"] == pid:
            # Locked in the room for placing trackers: use where your head and bed were when
            # you started, not where your head is now (you move around while placing).
            if fz["mirrored"]:
                trackers = mirror_pose(trackers)
            fr = fz["fr"]
            out, self.recline = self.layout(trackers, fr)
            self.frame = {"pid": pid, "mirrored": fz["mirrored"], "fr": fr, "trackers": trackers}
            self.surface = fr["surface"]
            self.fit_legs(out, d)
            self.keep_knees_bent(out, category, fr["fyaw"], fr["sc"], d)
            return out
        mirrored = category == "lay_side" and self.side_left and not self.preview_pose
        if mirrored:
            trackers = mirror_pose(trackers)
        key = (pid, mirrored, self.state)
        if self.anchor_key != key or self.anchor is None:
            self.anchor = (head_p, self.pose_frame_yaw(category, head_q))
            self.anchor_key = key
        origin, fyaw = self.anchor
        live_yaw = self.pose_frame_yaw(category, head_q)
        if not lying:
            fyaw = live_yaw
            self.anchor = (origin, fyaw)
        # re-anchor if you move away from where the pose started
        moved = not lying and (length(flat(sub(head_p, origin))) > 0.45 or abs(head_p[1] - origin[1]) > 0.30)
        if moved or abs(wrap(live_yaw - fyaw)) > math.radians(60):
            self.anchor = (head_p, live_yaw)
            origin, fyaw = self.anchor
            self.start_blend()
        sc = d["scale"]
        # Your neck barely moves when you turn or nod, but your eyes (the headset) swing
        # around it. Body parts that follow you use a "steady head": where your eyes would be
        # with your head held straight on your neck, facing the way your body faces.
        neck = add(head_p, qrot(head_q, (0.0, -0.10 * sc, 0.10 * sc)))
        if lying:
            face_up = {"lay_back": 1.0, "lay_stomach": -1.0}.get(category, 0.0)
            to_head = qrot(qyaw(fyaw), (0.0, 0.0, 0.10 * sc))    # frame +Z points toward the head
            steady = add(add(neck, to_head), (0.0, 0.10 * sc * face_up, 0.0))
            origin = steady  # the body hangs off your neck; only its direction is anchored
        else:
            steady = add(neck, qrot(qyaw(fyaw), (0.0, 0.10 * sc, -0.10 * sc)))
        self.steady_head = steady
        surface = self.surface_height(category, origin[1], d)
        self.surface = surface
        fr = {"category": category, "lying": lying, "origin": origin, "steady": steady,
              "fyaw": fyaw, "sc": sc, "surface": surface, "hips_dy": d["hips_dy"].get(category, 0.0)}
        out, self.recline = self.layout(trackers, fr)
        # remembered so a controller placement can be turned back into pose values
        self.frame = {"pid": pid, "mirrored": mirrored, "fr": fr, "trackers": trackers}
        if category == "sit_chair" and self.sit_feet:
            self.plant_feet(out, d)
        self.fit_legs(out, d)
        self.keep_knees_bent(out, category, fyaw, sc, d)
        if not category.startswith("lay") and "chest" in out and "hips" in out:
            # slouching/leaning back must not push the chest below the hips
            (cp, cq), hy = out["chest"], out["hips"][0][1]
            if cp[1] < hy + 0.15 * sc:
                out["chest"] = ((cp[0], hy + 0.15 * sc, cp[2]), cq)
        if self.body_yaw is None:
            self.body_yaw = fyaw
        return out

    def layout(self, trackers, fr):
        """Place every tracker of a pose. Pure: depends only on the pose values and the
        frame (where you are, which way the pose faces, the seat/bed height)."""
        category, lying, origin, steady = fr["category"], fr["lying"], fr["origin"], fr["steady"]
        fyaw, sc, surface = fr["fyaw"], fr["sc"], fr["surface"]

        def base_y(t, head_y):
            a = t.get("anchor", "head")
            if a == "floor" and category == "sit_floor":
                a = "surface"   # cross-legged sits on whatever you're on: the floor or the bed
            ref = self.floor() if a == "floor" else surface if a == "surface" else head_y
            dy = fr.get("hips_dy", 0.0) if (t is trackers["hips"] and a == "surface") else 0.0
            return ref + t["y"] * sc + dy

        # Recline: poses are authored lying flat. When your head is raised (pillows, propped
        # up, sitting up in bed) the torso is tilted, so the hips sit closer under your head,
        # the chest lies on the line from hips to head, and the legs stay flat on the bed.
        ht = trackers["hips"]
        shift, recline, spine_len = 0.0, 0.0, max(0.2, ht["z"] * sc)
        hips_y = base_y(ht, origin[1])
        if lying and ht["z"] > 0.2:
            v = max(0.0, origin[1] - hips_y)
            reach = math.sqrt(max(0.0, spine_len ** 2 - v * v))
            shift = spine_len - reach
            recline = math.degrees(math.asin(min(1.0, v / spine_len)))

        out = {}
        for name in TRACKERS:
            t = trackers[name]
            o = steady if t.get("follow") else origin
            fq = qyaw(fyaw)
            z = t["z"] * sc
            on_spine = lying and ht["z"] > 0.2 and t["z"] < ht["z"] and name != "hips"
            if lying and not on_spine:
                z -= shift                       # hips and legs slide toward you as you sit up
            elif on_spine:
                z = t["z"] / ht["z"] * (spine_len - shift)
            p = add(o, qrot(fq, (t["x"] * sc, 0.0, -z)))
            if on_spine and t.get("anchor", "head") == "head":
                frac = t["z"] / ht["z"]          # chest: along the line from head to hips
                y = o[1] + (hips_y - origin[1]) * frac + t["y"] * sc
            else:
                y = base_y(t, o[1])
            p = (p[0], y, p[2])
            pitch = t["pitch"]
            if category == "lay_back" and recline > 0:
                pitch -= recline * (1.0 if on_spine else 0.5 if name == "hips" else 0.0)
            q = qmul(fq, qeuler(pitch, t["yaw"], t["roll"]))
            out[name] = (p, q)
        return out, recline

    def solve_placement(self, name, target):
        """Find the pose values (x, y, z) that put tracker `name` at `target` in the current
        pose frame. Solved numerically so it matches layout() exactly, including recline."""
        fm = self.frame
        trackers = copy.deepcopy(fm["trackers"])
        t = trackers[name]
        v = [t["x"], t["y"], t["z"]]

        def pos(vals):
            t["x"], t["y"], t["z"] = vals
            return self.layout(trackers, fm["fr"])[0][name][0]

        for _ in range(20):
            p0 = pos(v)
            r = sub(target, p0)
            if length(r) < 1e-4:
                break
            h = 1e-3
            cols = []
            for i in range(3):
                vv = list(v)
                vv[i] += h
                cols.append(mul(sub(pos(vv), p0), 1.0 / h))
            # solve J * dv = r (J columns = cols) with Cramer's rule
            det = dot(cols[0], cross(cols[1], cols[2]))
            if abs(det) < 1e-9:
                break
            dv = (dot(r, cross(cols[1], cols[2])) / det,
                  dot(cols[0], cross(r, cols[2])) / det,
                  dot(cols[0], cross(cols[1], r)) / det)
            v = [v[i] + max(-0.5, min(0.5, dv[i])) for i in range(3)]
        return v, length(sub(target, pos(v)))

    def plant_feet(self, out, d):
        """Sitting down from standing: keep each foot where it was planted, as long as that's
        near where the pose wants it (a pose with crossed or tucked feet still wins)."""
        floor = self.floor()
        for (pos, yaw), side in zip(self.sit_feet, ("left", "right")):
            fp, fq = out[side + "_foot"]
            planted = (pos[0], floor + d["ankle"], pos[2])
            if length(flat(sub(planted, fp))) < 0.40 * d["scale"]:
                out[side + "_foot"] = (planted, qyaw(yaw))

    def fit_legs(self, out, d, pull_feet=True):
        """Make every leg anatomically possible for your leg lengths: the knee is solved from
        the hip joint and the ankle (thigh and shin exactly your length), bending the way the
        pose's knee points. A foot out of reach is pulled in along the leg."""
        if not all(k in out for k in ("hips", "left_knee", "right_knee", "left_foot", "right_foot")):
            return
        hips, hq = out["hips"]
        right = qrot(hq, (1.0, 0.0, 0.0))
        pelvis_fwd = qrot(hq, (0.0, 0.0, -1.0))
        l1, l2 = d["thigh"], d["shin"]
        reach = (l1 + l2) * 0.995
        for side, sign in (("left", -1.0), ("right", 1.0)):
            hip = add(hips, mul(right, sign * d["hip_w"]))
            ankle, fq = out[side + "_foot"]
            hint_knee = out[side + "_knee"][0]
            v = sub(ankle, hip)
            dist = length(v)
            if dist < 1e-4:
                continue
            if pull_feet and dist > reach:
                ankle = add(hip, mul(v, reach / dist))
                out[side + "_foot"] = (ankle, fq)
                v = sub(ankle, hip)
                dist = reach
            ldir = mul(v, 1.0 / dist)
            s = max(0.0, min(1.0, dot(sub(hint_knee, hip), v) / (dist * dist)))
            off = sub(hint_knee, add(hip, mul(v, s)))
            if length(off) < 0.02:
                off = pelvis_fwd
            knee, bend = self.two_bone(hip, ankle, off, l1, l2)
            out[side + "_knee"] = (add(knee, mul(bend, 0.05 * d["scale"])), qlook(bend, sub(hip, knee)))

    def keep_knees_bent(self, out, category, fyaw, sc, d):
        """A knee almost on the straight hip-foot line leaves VRChat guessing which way to
        bend your avatar's (differently sized) leg, so it bends sideways or into the bed.
        Keep every knee clearly bent forward (the way the pelvis faces), measured from
        each hip joint so the normal sideways gap between the legs doesn't count."""
        min_off = 0.08 * sc
        hips, hq = out["hips"]
        pelvis_right = qrot(hq, (1.0, 0.0, 0.0))
        pelvis_fwd = qrot(hq, (0.0, 0.0, -1.0))   # knees bend this way (up on your back, down on your stomach)
        for side, sign in (("left", -1.0), ("right", 1.0)):
            hip = add(hips, mul(pelvis_right, sign * d["hip_w"]))
            (k, kq), f = out[side + "_knee"], out[side + "_foot"][0]
            line = sub(f, hip)
            ll = dot(line, line)
            if ll < 1e-6:
                continue
            ldir = mul(line, 1.0 / math.sqrt(ll))
            s = max(0.0, min(1.0, dot(sub(k, hip), line) / ll))
            on_line = add(hip, mul(line, s))
            off = sub(k, on_line)
            # bending direction: perpendicular to the leg and to the hip axis
            axis = norm(sub(pelvis_right, mul(ldir, dot(pelvis_right, ldir))), (1.0, 0.0, 0.0))
            bend_dir = norm(sub(pelvis_fwd, add(mul(ldir, dot(pelvis_fwd, ldir)), mul(axis, dot(pelvis_fwd, axis)))), pelvis_fwd)
            bend = dot(off, bend_dir)
            if bend >= min_off:
                continue
            out[side + "_knee"] = (add(k, mul(bend_dir, min_off - bend)), kq)

    def start_blend(self):
        if self.last_out:
            self.blend_from = self.last_out
            self.blend_start = self.now

    # -- main ---------------------------------------------------------------
    def update(self, now, dt, head_p, head_q, hands, ctrls=None):
        self.now = now
        d = self.dims()
        s = self.store.settings
        if self.prev_head is not None and dt > 0:
            v = mul(sub(head_p, self.prev_head), 1.0 / dt)
            self.head_vel = lerp(self.head_vel, v, min(1.0, dt * 8))
        self.prev_head = head_p
        up = qrot(head_q, (0, 1, 0))
        if s.get("auto_height") and up[1] > 0.9 and abs(self.head_vel[1]) < 0.3:
            h = head_p[1] - self.floor()
            if h > s["eye_height"] and h < 2.3:
                s["eye_height"] += (h - s["eye_height"]) * min(1.0, dt * 0.5)

        if self.freeze and now >= self.freeze["until"]:
            self.freeze = None
            self.anchor_key = None
        if now < self.stance_until:
            source = "stance"
        elif self.freeze and self.freeze["pid"] in self.store.poses:
            source = "pose:" + self.freeze["pid"]   # locked while placing: no pose switching
        else:
            source = self.detect(now, head_p, head_q, d)
        if source != self.last_source:
            self.start_blend()
            if self.last_source == "stand" and self.feet and self.state == "sit_chair":
                self.sit_feet = [(f.pos, f.yaw) for f in self.feet]   # feet stay where they were
            elif self.state != "sit_chair":
                self.sit_feet = None
            self.last_source = source
            if source == "stand":
                self.feet = None
        if source == "stance":
            self.surface = None
            out = self.stance(head_p, head_q, d)
        elif source == "stand":
            self.surface = None
            out = self.standing(dt, head_p, head_q, hands, d)
        else:
            out = self.posed(dt, source[5:], head_p, head_q, hands, d)

        if self.blend_from:
            t = (now - self.blend_start) / self.BLEND_TIME
            if t >= 1:
                self.blend_from = None
            else:
                e = t * t * (3 - 2 * t)
                out = {k: (lerp(self.blend_from[k][0], p, e), qslerp(self.blend_from[k][1], q, e))
                       for k, (p, q) in out.items()}
                # blending knees in a straight line folds legs through themselves; re-solve them
                self.fit_legs(out, d, pull_feet=False)
        self.last_out = out
        out = dict(out)
        out.update(self.arms(head_p, head_q, ctrls or {}, out, d))
        return out

    def stance(self, head_p, head_q, d):
        """Standing straight under your head, wherever you are (also in bed), for
        calibrating full body tracking in VRChat."""
        fwd = qrot(head_q, (0.0, 0.0, -1.0))
        up = qrot(head_q, (0.0, 1.0, 0.0))
        heading = flat(fwd) if length(flat(fwd)) > 0.3 else flat(mul(up, -1 if fwd[1] > 0 else 1))
        self.body_yaw = yaw_of(norm(heading))
        yq = qyaw(self.body_yaw)
        right, front = qrot(yq, (1.0, 0.0, 0.0)), qrot(yq, (0.0, 0.0, -1.0))
        sc, e = d["scale"], d["eye"]
        base = add(flat(head_p), mul(front, -0.06 * sc))   # body sits slightly behind the eyes
        at = lambda h: (base[0], head_p[1] - (e - h), base[2])
        out = {"hips": (at(d["pelvis"]), yq),
               "chest": (add(at(d["chest"]), mul(front, 0.07 * sc * d["chest_f"])), yq)}
        knee_h = d["ankle"] + d["shin"]
        for side, sign in (("left", -1.0), ("right", 1.0)):
            out[side + "_foot"] = (add(at(d["ankle"]), mul(right, sign * d["stance"])), yq)
            out[side + "_knee"] = (add(add(at(knee_h), mul(right, sign * d["hip_w"])), mul(front, 0.05 * sc)), yq)
        self.feet = None
        return out

    # -- elbows from controllers ----------------------------------------------
    def arms(self, head_p, head_q, ctrls, body, d):
        sc = d["scale"]
        neck = add(head_p, qrot(head_q, (0.0, -0.10 * sc, 0.10 * sc)))
        hips = body["hips"][0]
        down = norm(sub(hips, neck), (0.0, -1.0, 0.0))            # along the torso
        if self.state.startswith("lay") and self.last_source != "stand":
            right = qrot(head_q, (1.0, 0.0, 0.0))                  # head lines up with the body
        else:
            right = qrot(qyaw(self.body_yaw or 0.0), (1.0, 0.0, 0.0))
        right = norm(sub(right, mul(down, dot(right, down))), (1.0, 0.0, 0.0))
        out = {}
        for side, sign in (("left", -1.0), ("right", 1.0)):
            shoulder = add(add(neck, mul(right, sign * d["shoulder_w"])), mul(down, 0.03 * d["stature"]))
            c = ctrls.get(side)
            if c:
                cp, cq = c
                wrist = add(cp, qrot(cq, (0.0, 0.0, 0.06 * sc)))     # wrist sits behind the grip
                back = qrot(cq, (0.0, 0.0, 1.0))                   # along the forearm toward the elbow
                hint = norm(add(add(mul(back, 1.0), mul(down, 0.6)), mul(right, sign * 0.3)), down)
            else:                                                  # controller lost: arm hangs down
                wrist = add(shoulder, mul(down, (d["upper_arm"] + d["forearm"]) * 0.95))
                hint = norm(add(mul(right, sign), mul(qrot(qyaw(self.body_yaw or 0.0), (0, 0, 1)), 0.5)))
            elbow, bend = self.two_bone(shoulder, wrist, hint, d["upper_arm"], d["forearm"])
            fore = norm(sub(wrist, elbow), down)
            out[side + "_elbow"] = (add(elbow, mul(bend, 0.03 * sc)), qlook(fore, sub(shoulder, elbow)))
        return out

    def describe(self):
        if self.freeze:
            return f"Locked in place for placing ({self.freeze['until'] - self.now:.0f} s)"
        if self.now < self.stance_until:
            return f"Calibration stance ({self.stance_until - self.now:.0f} s)"
        if self.preview_pose:
            return "Previewing: " + self.store.poses.get(self.preview_pose, {}).get("name", "?")
        mode = self.store.settings.get("mode", "auto")
        if mode == "stand":
            return "Standing (locked)"
        if mode not in ("auto", "standing", "bed") and mode in self.store.poses:
            return "Locked: " + self.store.poses[mode]["name"]
        if self.state == "stand":
            return "Standing / walking"
        label = CATEGORIES.get(self.state, self.state)
        if self.state == "lay_side":
            label += " (left side)" if self.side_left else " (right side)"
        return label

# ----------------------------------------------------------------------------- OSC

def osc_message(address, *floats):
    def pad(b):
        return b + b"\0" * (4 - len(b) % 4)
    data = pad(address.encode()) + pad(("," + "f" * len(floats)).encode())
    return data + b"".join(struct.pack(">f", f) for f in floats)


class OscOut:
    def __init__(self, store):
        self.store = store
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, trackers, head):
        s = self.store.settings
        addr = (s.get("osc_host", "127.0.0.1"), int(s.get("osc_port", 9000)))
        msgs = []
        for name, (p, q) in trackers.items():
            if not s["enabled"].get(name, True):
                continue
            up, ue = to_unity(p, q)
            i = OSC_INDEX[name]
            msgs.append(osc_message(f"/tracking/trackers/{i}/position", *up))
            msgs.append(osc_message(f"/tracking/trackers/{i}/rotation", *ue))
        if head and s.get("send_head_alignment", True):
            up, ue = to_unity(*head)
            msgs.append(osc_message("/tracking/trackers/head/position", *up))
            msgs.append(osc_message("/tracking/trackers/head/rotation", *ue))
        for m in msgs:
            try:
                self.sock.sendto(m, addr)
            except OSError:
                pass

# ----------------------------------------------------------------------------- app

class App:
    def __init__(self, simulate=False):
        self.store = Store()
        self.est = Estimator(self.store)
        self.osc = OscOut(self.store)
        self.lock = threading.Lock()
        self.status = {"xr": "starting", "devices": [], "last": 0.0}
        self.head = None
        self.trackers = {}
        self.simulate = simulate
        self.paused = False
        self.seen_errors = set()
        self.controllers = []        # positions of tracked controllers
        self.calib = None            # {"kind": "chair"/"bed", "deadline": t} while counting down
        self.calib_msg = ""
        self.ctrls = {}              # controller poses by side ("left"/"right")
        self.place = None            # placing a pose tracker with a controller (countdown)
        self.place_msg = ""
        self.playspace_moved = False

    def log(self, msg):
        print(time.strftime("%H:%M:%S"), msg, flush=True)

    def room_transform(self, stage):
        """Stage -> room transform. The room frame is the stage as it was when Legwork first
        saw the playspace offset (saved), so calibrations stay valid when you move it."""
        if not stage or len(stage) != 7:
            return IDENTITY_POSE
        offset = ((stage[0], stage[1], stage[2]), qnorm(tuple(stage[3:7])))
        st = self.store
        ref = st.settings.get("room_ref")
        if not ref or len(ref) != 7:
            with st.lock:
                st.settings["room_ref"] = [round(v, 6) for v in stage]
                st.save_settings()
            self.log("remembered where your playspace is; moving it now moves the body with it")
            ref = stage
        ref = ((ref[0], ref[1], ref[2]), qnorm(tuple(ref[3:7])))
        self.playspace_moved = length(sub(offset[0], ref[0])) > 0.01 or abs(dot(offset[1], ref[1])) < 0.9999
        return pose_mul(pose_inv(ref), offset)

    def process(self, now, head, hands, ctrls=None, space=IDENTITY_POSE, head_stage=None):
        with self.lock:
            if self.calib and time.monotonic() >= self.calib["deadline"]:
                self.finish_calibration()
            if self.place and time.monotonic() >= self.place["deadline"]:
                self.finish_place()
            dt = min(0.1, max(0.0, now - self.status["last"])) if self.status["last"] else 0.0
            self.status["last"] = now
            self.head = head
            if self.paused:
                return
            with self.store.lock:
                self.trackers = self.est.update(now, dt, head[0], head[1], hands, ctrls)
            if space is IDENTITY_POSE:
                self.osc.send(self.trackers, head)
            else:
                back = pose_inv(space)   # room -> current playspace, which is what VRChat uses
                self.osc.send({k: pose_mul(back, v) for k, v in self.trackers.items()}, head_stage or head)

    def xr_loop(self):
        env = dict(os.environ)
        active = Path(env.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "openxr/1/active_runtime.json"
        if "XR_RUNTIME_JSON" not in env and not active.exists() and WIVRN_RUNTIME.exists():
            env["XR_RUNTIME_JSON"] = str(WIVRN_RUNTIME)
        # read the playspace offset (WayVR space drag etc.) so the body moves with it
        env["LEGWORK_LIBMONADO"] = find_libmonado(env.get("XR_RUNTIME_JSON") or
                                                  (active.resolve() if active.exists() else WIVRN_RUNTIME))
        waiting_logged = False
        while True:
            try:
                proc = subprocess.Popen([str(XR_HELPER), "90"], stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, text=True, env=env)
            except OSError as e:
                self.log(f"cannot start {XR_HELPER}: {e}")
                time.sleep(5)
                continue
            threading.Thread(target=self.stderr_reader, args=(proc,), daemon=True).start()
            got = False
            for line in proc.stdout:
                try:
                    sample = json.loads(line)
                except ValueError:
                    continue
                if not got:
                    got = True
                    waiting_logged = False
                    self.seen_errors.clear()
                    self.status["xr"] = "connected"
                    self.log("connected to WiVRn")
                self.handle_sample(sample)
            proc.wait()
            if got:
                self.log("lost connection to WiVRn")
            elif not waiting_logged:
                self.log("waiting for WiVRn to start...")
                waiting_logged = True
            self.status["xr"] = "waiting for WiVRn"
            time.sleep(3)

    def handle_sample(self, sample):
        if not sample.get("head"):
            self.status["xr"] = "connected (headset not tracking)"
            return
        self.status["xr"] = "tracking"
        # Work in the real room, not the playspace: moving the playspace (WayVR) shifts
        # every stage pose, but your bed and floor stay where they are.
        space = self.room_transform(sample.get("stage"))
        room = lambda p, q: pose_mul(space, (p, q))
        h = sample["head"]
        head_stage = ((h[0], h[1], h[2]), qnorm(tuple(h[3:7])))
        head = room(*head_stage)
        hands, devs, ctrls = [], [], {}
        for serial, dv in sample.get("devs", {}).items():
            devs.append(dv.get("name", serial))
            label = (serial + " " + dv.get("name", "")).lower()
            is_hand = "controller" in label or " hand" in label
            if dv.get("pose") and is_hand and ("left" in label or "right" in label):
                cp = room(tuple(dv["pose"][:3]), qnorm(tuple(dv["pose"][3:7])))
                hands.append(cp[0])
                side = "left" if "left" in label else "right"
                if "controller" in label or side not in ctrls:  # prefer controllers over hands
                    ctrls[side] = cp
        self.status["devices"] = devs
        self.controllers = hands
        self.ctrls = ctrls
        self.process(sample["t"], head, hands[:2] if len(hands) >= 2 else [], ctrls,
                     space=space, head_stage=head_stage)

    def finish_calibration(self):
        kind = self.calib["kind"]
        self.calib = None
        if not self.controllers:
            self.calib_msg = f"Couldn't set the {kind} height: no controller is being tracked."
            return
        low = min(c[1] for c in self.controllers)
        h = round(low - CONTROLLER_REST_HEIGHT - float(self.store.settings["floor_offset"]), 3)
        if not 0.05 <= h <= 1.5:
            self.calib_msg = f"Couldn't set the {kind} height: got {h:.2f} m, which doesn't look like a {kind}."
            return
        with self.store.lock:
            self.store.settings[kind + "_height"] = h
            self.store.save_settings()
        self.est.anchor_key = None
        self.calib_msg = f"{kind.capitalize()} height set to {h:.2f} m."
        self.log(self.calib_msg)

    def finish_place(self):
        pl, self.place = self.place, None
        est, st = self.est, self.store
        label = pl["tracker"].replace("_", " ")
        fm = est.frame
        if est.last_source != "pose:" + pl["pid"] or not fm or fm["pid"] != pl["pid"]:
            self.place_msg = (f"Couldn't place the {label}: Legwork isn't using this pose right now. "
                              "Get into the pose (or press Preview in VR) and try again.")
            return
        c = self.ctrls.get(pl["hand"])
        if not c:
            self.place_msg = f"Couldn't place the {label}: your {pl['hand']} controller isn't tracked."
            return
        # in a mirrored pose (lying on the left side) your left knee is the pose's right knee
        name = mirror_tracker_name(pl["tracker"]) if fm["mirrored"] else pl["tracker"]
        (x, y, z), err = est.solve_placement(name, c[0])
        if err > 0.02:
            self.place_msg = f"Couldn't place the {label} there (off by {err * 100:.0f} cm). Try a spot closer to your body."
            return
        with st.lock:
            tr = st.poses[pl["pid"]]["trackers"][pl["tracker"]]
            tr["x"], tr["y"], tr["z"] = round(-x if fm["mirrored"] else x, 3), round(y, 3), round(z, 3)
            st.poses[pl["pid"]]["edited"] = True
            st.save_poses()
        if est.freeze:
            est.freeze["until"] = max(est.freeze["until"], est.now + 90.0)
        self.place_msg = f"Placed the {label} where your {pl['hand']} controller was."
        self.log(self.place_msg + f" ({st.poses[pl['pid']]['name']})")

    def stderr_reader(self, proc):
        for line in proc.stderr:
            line = line.strip()
            if line.startswith("legwork-xr: device") or "failed" in line:
                if line not in self.seen_errors:  # don't repeat the same error every retry
                    self.seen_errors.add(line)
                    self.log(line)

    def sim_loop(self):
        """Fake head motion for testing without a headset."""
        self.status["xr"] = "simulated"
        t0 = time.monotonic()
        while True:
            now = time.monotonic()
            t = (now - t0) % 40
            if t < 10:      # standing, walking in a circle
                a = t * 0.4
                pos = (math.sin(a) * 0.8, 1.6, math.cos(a) * 0.8)
                q = qyaw(a + math.pi / 2)
            elif t < 20:    # sitting
                pos, q = (0, 1.15, 0), qyaw(0.3)
            elif t < 30:    # lying on back
                pos, q = (0, 0.75, 0), qmul(qyaw(0.5), qaxis((1, 0, 0), math.radians(80)))
            else:           # lying on the left side
                pos, q = (0, 0.75, 0), qmul(qyaw(0.5), qaxis((0, 0, 1), math.radians(80)))
            self.process(now, (pos, q), [])
            time.sleep(1 / 90)

    def run(self, port):
        threading.Thread(target=self.sim_loop if self.simulate else self.xr_loop, daemon=True).start()
        server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(self))
        self.log(f"Legwork running. Editor: http://127.0.0.1:{port}")
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass

    # -- API -------------------------------------------------------------------
    def api_state(self):
        with self.lock, self.store.lock:
            if self.calib and time.monotonic() > self.calib["deadline"] + 1.0:
                self.finish_calibration()  # no tracking data arrived to finish it
            if self.place and time.monotonic() > self.place["deadline"] + 1.0:
                self.finish_place()
            ser = lambda tr: {k: {"p": list(p), "q": list(q)} for k, (p, q) in tr.items()}
            return {
                "status": {**self.status, "age": time.monotonic() - self.status["last"] if self.status["last"] else None},
                "state": self.est.describe(),
                "paused": self.paused,
                "head": {"p": list(self.head[0]), "q": list(self.head[1])} if self.head else None,
                "trackers": ser(self.trackers),
                "settings": self.store.settings,
                "preview": self.est.preview_pose,
                "controllers_low": (min(c[1] for c in self.controllers) - CONTROLLER_REST_HEIGHT
                                    - float(self.store.settings["floor_offset"])) if self.controllers else None,
                "calib": {"kind": self.calib["kind"], "remaining": max(0.0, self.calib["deadline"] - time.monotonic())}
                         if self.calib else None,
                "calib_msg": self.calib_msg,
                "surface": self.est.surface,
                "stance": max(0.0, self.est.stance_until - self.est.now),
                "active_pose": self.est.last_source[5:] if (self.est.last_source or "").startswith("pose:") else None,
                "place": {"tracker": self.place["tracker"], "hand": self.place["hand"], "pid": self.place["pid"],
                          "remaining": max(0.0, self.place["deadline"] - time.monotonic())} if self.place else None,
                "place_msg": self.place_msg,
                "locked": {"pid": self.est.freeze["pid"], "remaining": max(0.0, self.est.freeze["until"] - self.est.now)}
                          if self.est.freeze else None,
            }

    def api_config(self):
        with self.store.lock:
            return {"poses": self.store.poses, "categories": CATEGORIES, "trackers": TRACKERS, "outputs": OUTPUTS,
                    "settings": self.store.settings, "defaults": DEFAULT_POSES}

    def api_post(self, path, body):
        st = self.store
        with st.lock:
            if path == "/api/settings":
                for k, v in body.items():
                    if k in ("category_pose", "enabled", "body") and isinstance(v, dict):
                        st.settings[k].update(v)
                    elif k in DEFAULT_SETTINGS:
                        st.settings[k] = v
                st.save_settings()
            elif path == "/api/calibrate":
                if self.head:
                    st.settings["eye_height"] = round(self.head[0][1] - float(st.settings["floor_offset"]), 3)
                    st.save_settings()
                else:
                    return {"error": "No headset data yet. Start WiVRn and put the headset on."}
            elif path == "/api/pose/save":
                pid, pose = body["id"], body["pose"]
                if pid not in st.poses:
                    return {"error": "unknown pose"}
                p = st.poses[pid]
                p["edited"] = True
                p["name"] = str(pose.get("name", p["name"]))[:60]
                for t in TRACKERS:
                    src = pose["trackers"][t]
                    for k in ("x", "y", "z", "pitch", "yaw", "roll"):
                        p["trackers"][t][k] = float(src[k])
                    p["trackers"][t]["follow"] = bool(src["follow"])
                    p["trackers"][t]["anchor"] = src["anchor"] if src.get("anchor") in ANCHORS else "head"
                st.save_poses()
                self.est.anchor_key = None
            elif path == "/api/pose/new":
                src = st.poses.get(body.get("from"))
                if not src:
                    return {"error": "unknown pose"}
                n = 1
                while f"custom_{n}" in st.poses:
                    n += 1
                pid = f"custom_{n}"
                st.poses[pid] = {"name": str(body.get("name") or src["name"] + " copy")[:60],
                                 "category": src["category"], "trackers": copy.deepcopy(src["trackers"]),
                                 "builtin": False}
                st.save_poses()
                return {"ok": True, "id": pid}
            elif path == "/api/pose/delete":
                pid = body.get("id")
                if pid in st.poses and not st.poses[pid].get("builtin"):
                    del st.poses[pid]
                    for c, v in st.settings["category_pose"].items():
                        if v == pid:
                            st.settings["category_pose"][c] = c
                    if st.settings.get("mode") == pid:
                        st.settings["mode"] = "auto"
                    if self.est.preview_pose == pid:
                        self.est.preview_pose = None
                    st.save_poses()
                    st.save_settings()
            elif path == "/api/pose/reset":
                pid = body.get("id")
                if pid in DEFAULT_POSES:
                    st.poses[pid] = dict(copy.deepcopy(DEFAULT_POSES[pid]), builtin=True)
                    st.save_poses()
                    self.est.anchor_key = None
            elif path == "/api/preview":
                pid = body.get("id")
                self.est.preview_pose = pid if pid in st.poses else None
                self.est.anchor_key = None
            elif path == "/api/calibrate-surface":
                kind = body.get("kind")
                if kind not in ("chair", "bed"):
                    return {"error": "unknown surface"}
                if body.get("clear"):
                    st.settings[kind + "_height"] = None
                    st.save_settings()
                    self.calib_msg = f"{kind.capitalize()} height cleared; it will be estimated from your head."
                else:
                    self.calib = {"kind": kind, "deadline": time.monotonic() + 5.0}
                    self.calib_msg = ""
                self.est.anchor_key = None
            elif path == "/api/pose/place":
                pid, tracker, hand = body.get("id"), body.get("tracker"), body.get("hand")
                if pid not in st.poses or tracker not in TRACKERS or hand not in ("left", "right"):
                    return {"error": "bad placement request"}
                est = self.est
                if not est.freeze or est.freeze["pid"] != pid:
                    if est.last_source != "pose:" + pid or not est.frame or est.frame["pid"] != pid:
                        return {"error": "Legwork isn't using this pose right now. Get into it (or press Preview in VR) first."}
                    # lock the body in the room where it is now
                    est.freeze = {"pid": pid, "mirrored": est.frame["mirrored"],
                                  "fr": copy.deepcopy(est.frame["fr"]), "until": est.now + 90.0}
                est.freeze["until"] = max(est.freeze["until"], est.now + 90.0)
                self.place = {"pid": pid, "tracker": tracker, "hand": hand, "deadline": time.monotonic() + 5.0}
                self.place_msg = ""
            elif path == "/api/pose/unlock":
                if self.est.freeze:
                    self.est.freeze = None
                    self.est.anchor_key = None
                    self.est.start_blend()
                self.place = None
                self.place_msg = ""
            elif path == "/api/stance":
                self.est.stance_until = (self.est.now + 30.0) if body.get("on") else 0.0
            elif path == "/api/pause":
                self.paused = bool(body.get("paused"))
            else:
                return {"error": "not found"}
        return {"ok": True}


def make_handler(app):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, code, data, ctype="application/json"):
            body = data if isinstance(data, bytes) else json.dumps(data).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.reply(200, (WEB_DIR / "index.html").read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self.reply(200, app.api_state())
            elif self.path == "/api/config":
                self.reply(200, app.api_config())
            else:
                self.reply(404, {"error": "not found"})

        def do_POST(self):
            # only accept requests from this page, not from other websites
            origin = self.headers.get("Origin")
            if origin and not origin.startswith(("http://127.0.0.1", "http://localhost")):
                return self.reply(403, {"error": "forbidden"})
            try:
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                res = app.api_post(self.path, body)
                self.reply(400 if "error" in res else 200, res)
            except (ValueError, KeyError, TypeError) as e:
                self.reply(400, {"error": f"bad request: {e}"})

    return Handler


def main():
    simulate = "--simulate" in sys.argv
    port = 7341
    for a in sys.argv[1:]:
        if a.startswith("--port="):
            port = int(a.split("=", 1)[1])
    App(simulate).run(port)


if __name__ == "__main__":
    main()
