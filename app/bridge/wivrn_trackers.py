#!/usr/bin/env python3
"""Real (non-OSC) trackers for VRChat through WiVRn: a tiny stand-in for the SlimeVR server.

WiVRn (Monado) has a built-in SolarXR client: when a headset connects, it looks for SlimeVR's
socket, asks which trackers exist and adds each one as a tracker device. xrizer/OpenComposite then
show those to VRChat as ordinary SteamVR trackers. This program answers on that socket with
Standable's 8 trackers, fed to it by the bridge over UDP 127.0.0.1:47291.

It runs on its own so Standable, its solver and the bridge can all restart while WiVRn keeps
its connection (WiVRn connects once per session, when the session starts, and never reconnects).
While no tracker data arrives the trackers follow the headset, so the body doesn't freeze.

    python3 wivrn_trackers.py          run (normally started by the tray app)
    python3 wivrn_trackers.py --stop   stop a running one
"""
import json
import math
import os
import selectors
import signal
import socket
import struct
import sys
import time
from pathlib import Path

RUNTIME = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp"))
PIDFILE = RUNTIME / "legwork-trackers.pid"
STATUSFILE = RUNTIME / "legwork-trackers.json"
UDP_ADDR = ("127.0.0.1", 47291)
SLIME = "dev.slimevr.SlimeVR"
FLATPAK_DATA = Path.home() / ".var/app/io.github.wivrn.wivrn/data"


def native_wivrn():
    """Is the WiVRn in use a normal (non-Flatpak) install? Only then is a socket in the runtime dir
    used: a Flatpak WiVRn would find a stale copy of it there after this program restarts."""
    active = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "openxr/1/active_runtime.json"
    if os.environ.get("XR_RUNTIME_JSON"):
        active = Path(os.environ["XR_RUNTIME_JSON"])
    if active.exists():
        r = str(active.resolve())
        return "wivrn" in r.lower() and "/flatpak/" not in r
    return not FLATPAK_DATA.parent.exists() and any(
        Path(p).exists() for p in ("/usr/bin/wivrn-server", "/usr/local/bin/wivrn-server"))

# name -> (tracker_num, SolarXR BodyPart, display name). Body parts only need to be ones the
# SteamVR-trackers setting below switches on.
TRACKERS = {
    "hips": (1, 5, "Hips"), "chest": (2, 3, "Chest"),
    "left_foot": (3, 10, "Left Foot"), "right_foot": (4, 11, "Right Foot"),
    "left_knee": (5, 6, "Left Knee"), "right_knee": (6, 7, "Right Knee"),
    "left_elbow": (7, 16, "Left Elbow"), "right_elbow": (8, 17, "Right Elbow"),
}
STALE = 0.25          # s without tracker data before the trackers follow the head instead
HEAD_ROLE = 19        # SolarXR TrackerRole::HMD (sent by Monado's feeder)


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


# ----------------------------------------------------------------------------- pose math
def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def qconj(q):
    return (-q[0], -q[1], -q[2], q[3])


def qnorm(q):
    n = math.sqrt(sum(c * c for c in q)) or 1.0
    return tuple(c / n for c in q)


def qrot(q, v):
    return qmul(qmul(q, (v[0], v[1], v[2], 0.0)), qconj(q))[:3]


def pmul(a, b):  # pose = (pos, quat); a∘b
    r = qrot(a[1], b[0])
    return ((a[0][0] + r[0], a[0][1] + r[1], a[0][2] + r[2]), qnorm(qmul(a[1], b[1])))


def pinv(a):
    qi = qconj(a[1])
    p = qrot(qi, a[0])
    return ((-p[0], -p[1], -p[2]), qi)


def yaw_only(q):
    fwd = qrot(q, (0.0, 0.0, -1.0))
    yaw = math.atan2(-fwd[0], -fwd[2])
    return (0.0, math.sin(yaw / 2), 0.0, math.cos(yaw / 2))


def blend(a, b, t):
    """Move pose a towards b by t (lerp + nlerp)."""
    p = tuple(x + (y - x) * t for x, y in zip(a[0], b[0]))
    qb = b[1] if sum(x * y for x, y in zip(a[1], b[1])) >= 0 else tuple(-c for c in b[1])
    return p, qnorm(tuple(x + (y - x) * t for x, y in zip(a[1], qb)))


def pose_from(v):
    return (tuple(v[:3]), qnorm(tuple(v[3:7])))


# ----------------------------------------------------------------------------- flatbuffers
class FB:
    """Just enough of a FlatBuffers writer for SolarXR: tables, vectors of tables, strings, inline
    structs. Children are written after their parents (forward offsets, as readers expect)."""

    def __init__(self):
        self.b = bytearray(4)  # root offset

    def _align(self, n):
        while len(self.b) % n:
            self.b.append(0)

    def finish(self, root):
        struct.pack_into("<I", self.b, 0, self._emit(root))
        return bytes(self.b)

    def _emit(self, obj):
        kind = obj[0]
        if kind == "table":
            return self._table(obj[1])
        if kind == "vec":
            return self._vector(obj[1])
        if kind == "str":
            self._align(4)
            pos = len(self.b)
            data = obj[1].encode()
            self.b += struct.pack("<I", len(data)) + data + b"\0"
            return pos
        raise ValueError(kind)

    def _table(self, fields):
        # fields: {index: ("u8", v) | ("f32", (..)) | ("obj", child)}
        n = max(fields) + 1 if fields else 0
        wide = [(i, f) for i, f in sorted(fields.items()) if f[0] != "u8"]
        narrow = [(i, f) for i, f in sorted(fields.items()) if f[0] == "u8"]
        layout, size = {}, 4
        for i, f in wide:
            layout[i] = size
            size += 4 if f[0] == "obj" else 4 * len(f[1])
        for i, f in narrow:
            layout[i] = size
            size += 1
        size = (size + 3) & ~3
        self._align(2)
        vt = len(self.b)
        vtsize = 4 + 2 * n
        self.b += struct.pack("<HH", vtsize, size) + b"".join(
            struct.pack("<H", layout.get(i, 0)) for i in range(n))
        self._align(4)
        tpos = len(self.b)
        self.b += bytes(size)
        struct.pack_into("<i", self.b, tpos, tpos - vt)
        for i, f in narrow:
            self.b[tpos + layout[i]] = f[1] & 0xFF
        children = []
        for i, f in wide:
            if f[0] == "f32":
                struct.pack_into(f"<{len(f[1])}f", self.b, tpos + layout[i], *f[1])
            else:
                children.append((tpos + layout[i], f[1]))
        for ref, child in children:
            pos = self._emit(child)
            struct.pack_into("<I", self.b, ref, pos - ref)
        return tpos

    def _vector(self, items):
        self._align(4)
        pos = len(self.b)
        self.b += struct.pack("<I", len(items)) + bytes(4 * len(items))
        for k, item in enumerate(items):
            ref = pos + 4 + 4 * k
            p = self._emit(item)
            struct.pack_into("<I", self.b, ref, p - ref)
        return pos


def fb_table(buf, ref):
    """-> (table position, [field positions or 0]) for the table the uoffset at `ref` points to."""
    t = ref + struct.unpack_from("<I", buf, ref)[0]
    vt = t - struct.unpack_from("<i", buf, t)[0]
    vtsize, _ = struct.unpack_from("<HH", buf, vt)
    offs = [struct.unpack_from("<H", buf, vt + 4 + 2 * i)[0] for i in range((vtsize - 4) // 2)]
    return t, [t + o if o else 0 for o in offs]


def fb_vector(buf, ref):
    v = ref + struct.unpack_from("<I", buf, ref)[0]
    n = struct.unpack_from("<I", buf, v)[0]
    return [v + 4 + 4 * k for k in range(n)]


def parse_bundle(buf):
    """-> (data feed message types, rpc message types) in a MessageBundle."""
    feeds, rpcs = [], []
    _, f = fb_table(buf, 0)
    if len(f) > 0 and f[0]:
        for ref in fb_vector(buf, f[0]):
            _, h = fb_table(buf, ref)
            if h and h[0]:
                feeds.append(buf[h[0]])
    if len(f) > 1 and f[1]:
        for ref in fb_vector(buf, f[1]):
            _, h = fb_table(buf, ref)
            if len(h) > 1 and h[1]:
                rpcs.append(buf[h[1]])
    return feeds, rpcs


FEED_POLL, FEED_START, FEED_UPDATE = 1, 2, 3
RPC_SETTINGS_REQUEST, RPC_SETTINGS_RESPONSE = 6, 7


def tracker_data(name, pose=None, info=False):
    num, part, label = TRACKERS[name]
    fields = {0: ("obj", ("table", {1: ("u8", num)}))}  # TrackerId.tracker_num (no device_id)
    if info:
        fields[1] = ("obj", ("table", {1: ("u8", part), 7: ("obj", ("str", label))}))  # TrackerInfo
    if pose:
        fields[3] = ("f32", pose[1])  # rotation (x, y, z, w)
        fields[4] = ("f32", pose[0])  # position
    return ("table", fields)


def bundle(trackers=None, settings=False):
    """MessageBundle with at most one DataFeedUpdate (synthetic_trackers) and/or a SettingsResponse."""
    fields = {}
    if trackers is not None:
        update = ("table", {1: ("obj", ("vec", trackers))})
        fields[0] = ("obj", ("vec", [("table", {0: ("u8", FEED_UPDATE), 1: ("obj", update)})]))
    if settings:
        on = {i: ("u8", 1) for i in range(15)}  # SteamVRTrackersSetting: everything on
        resp = ("table", {0: ("obj", ("table", on))})
        fields[1] = ("obj", ("vec", [("table", {1: ("u8", RPC_SETTINGS_RESPONSE), 2: ("obj", resp)})]))
    body = FB().finish(("table", fields))
    return struct.pack("<I", 4 + len(body)) + body


# ----------------------------------------------------------------------------- protobuf (feeder)
def pb_fields(data):
    i = 0
    while i < len(data):
        key, i = pb_varint(data, i)
        num, wt = key >> 3, key & 7
        if wt == 0:
            val, i = pb_varint(data, i)
        elif wt == 1:
            val, i = data[i:i + 8], i + 8
        elif wt == 2:
            n, i = pb_varint(data, i)
            val, i = data[i:i + n], i + n
        elif wt == 5:
            val, i = data[i:i + 4], i + 4
        else:
            return
        yield num, wt, val


def pb_varint(data, i):
    v = shift = 0
    while True:
        b = data[i]
        i += 1
        v |= (b & 0x7F) << shift
        shift += 7
        if not b & 0x80:
            return v & 0xFFFFFFFFFFFFFFFF, i


# ----------------------------------------------------------------------------- server
class Conn:
    def __init__(self, sock, kind):
        self.sock, self.kind, self.buf = sock, kind, bytearray()
        self.streaming = False


class Server:
    def __init__(self):
        self.sel = selectors.DefaultSelector()
        self.listeners = []
        self.conns = []
        self.trackers = {}          # name -> stage pose (last received)
        self.trackers_time = 0.0
        self.head = None            # head in stage space (from the bridge)
        self.head_time = 0.0
        self.carry = None           # trackers relative to the head's yaw frame, for when data stops
        self.raw_head = None        # head in WiVRn's raw device space (from Monado's feeder)
        self.head_ids = set()
        self.to_raw = None          # stage -> raw transform, smoothed
        self.sent = 0
        self.last_settings = 0.0
        self.running = True

    def socket_dirs(self):
        dirs = [FLATPAK_DATA / SLIME] if FLATPAK_DATA.parent.exists() else []
        if native_wivrn():
            dirs.append(RUNTIME)
        return dirs

    def listen(self):
        for d in self.socket_dirs():
            d.mkdir(parents=True, exist_ok=True)
            for name, kind in (("SlimeVRRpc", "rpc"), ("SlimeVRInput", "input")):
                path = d / name
                probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                try:
                    probe.connect(str(path))
                    probe.close()
                    sys.exit(f"{path} is in use (is SlimeVR or another copy running?)")
                except OSError:
                    probe.close()
                path.unlink(missing_ok=True)
                s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                s.bind(str(path))
                s.listen(4)
                s.setblocking(False)
                self.sel.register(s, selectors.EVENT_READ, ("listen", kind))
                self.listeners.append((s, path))
        u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        u.bind(UDP_ADDR)
        u.setblocking(False)
        self.sel.register(u, selectors.EVENT_READ, ("udp", None))
        self.udp = u
        log("waiting for WiVRn on " + ", ".join(str(p) for _, p in self.listeners if p.name == "SlimeVRRpc"))

    def close(self):
        for s, path in self.listeners:
            s.close()
            try:
                path.unlink()
            except OSError:
                pass

    # -- WiVRn side ---------------------------------------------------------------------------
    def accept(self, ls, kind):
        s, _ = ls.accept()
        s.setblocking(False)
        c = Conn(s, kind)
        self.conns.append(c)
        self.sel.register(s, selectors.EVENT_READ, ("conn", c))
        if kind == "rpc":
            log("WiVRn connected: it now has 8 trackers for VRChat")

    def drop(self, c):
        self.sel.unregister(c.sock)
        c.sock.close()
        self.conns.remove(c)
        if c.kind == "rpc":
            log("WiVRn disconnected (headset disconnected or WiVRn stopped)")
        else:
            self.head_ids.clear()
            self.raw_head = None

    def read(self, c):
        try:
            data = c.sock.recv(65536)
        except BlockingIOError:
            return
        except OSError:
            data = b""
        if not data:
            self.drop(c)
            return
        c.buf += data
        while len(c.buf) >= 4:
            n = struct.unpack_from("<I", c.buf, 0)[0]
            if n < 4 or n > 0x100000:
                self.drop(c)
                return
            if len(c.buf) < n:
                break
            msg, c.buf = bytes(c.buf[4:n]), c.buf[n:]
            try:
                (self.on_rpc if c.kind == "rpc" else self.on_input)(c, msg)
            except (struct.error, IndexError, ValueError) as e:
                log(f"bad message from WiVRn ignored ({e})")

    def send(self, c, data):
        try:
            c.sock.sendall(data)
        except OSError:
            self.drop(c)

    def on_rpc(self, c, msg):
        feeds, rpcs = parse_bundle(msg)
        if FEED_POLL in feeds:
            # first contact: the full tracker list, with names and body parts (exactly one update)
            poses = self.output_poses() or {}
            self.send(c, bundle([tracker_data(n, poses.get(n), info=True) for n in TRACKERS],
                                settings=RPC_SETTINGS_REQUEST in rpcs))
        elif RPC_SETTINGS_REQUEST in rpcs:
            self.send(c, bundle(settings=True))
        if FEED_START in feeds:
            c.streaming = True
            self.send(c, bundle(settings=True))  # switches the trackers on

    def on_input(self, c, msg):
        # Monado's feeder: protobuf ProtobufMessage { 1: Position, 3: TrackerAdded, ... }
        for num, wt, val in pb_fields(msg):
            if wt != 2:
                continue
            if num == 3:  # TrackerAdded
                f = {n: v for n, _, v in pb_fields(val)}
                if f.get(4) == HEAD_ROLE:
                    self.head_ids.add(f.get(1, 0))
            elif num == 1:  # Position
                f = {n: v for n, _, v in pb_fields(val)}
                if f.get(1, 0) not in self.head_ids or 8 not in f:
                    continue
                q = qnorm(tuple(struct.unpack("<f", f[k])[0] for k in (5, 6, 7, 8)))
                p = tuple(struct.unpack("<f", f[k])[0] if k in f else 0.0 for k in (2, 3, 4))
                self.raw_head = (p, q)
                self.update_to_raw()

    def update_to_raw(self):
        """stage->raw = raw_head ∘ stage_head⁻¹, smoothed (the two arrive a few ms apart);
        jumps (recentering, moving the playspace) are taken at once."""
        if not self.raw_head or not self.head or time.monotonic() - self.head_time > 0.2:
            return
        t = pmul(self.raw_head, pinv(self.head))
        if self.to_raw is None:
            self.to_raw = t
            return
        d = math.dist(t[0], self.to_raw[0])
        dot = abs(sum(x * y for x, y in zip(t[1], self.to_raw[1])))
        self.to_raw = t if d > 0.3 or dot < 0.97 else blend(self.to_raw, t, 0.05)

    # -- bridge side --------------------------------------------------------------------------
    def on_udp(self):
        while True:
            try:
                data = self.udp.recv(65536)
            except BlockingIOError:
                return
            try:
                d = json.loads(data)
            except ValueError:
                continue
            now = time.monotonic()
            if d.get("h"):
                self.head, self.head_time = pose_from(d["h"]), now
            if d.get("t"):
                self.trackers = {k: pose_from(v) for k, v in d["t"].items() if k in TRACKERS}
                self.trackers_time = now
                if self.head:
                    frame = (self.head[0], yaw_only(self.head[1]))
                    inv = pinv(frame)
                    self.carry = {k: pmul(inv, p) for k, p in self.trackers.items()}
            self.stream()

    def output_poses(self):
        """Tracker poses in WiVRn's device space, or None."""
        now = time.monotonic()
        if now - self.trackers_time < STALE:
            poses = self.trackers
        elif self.carry and self.head and now - self.head_time < STALE:
            frame = (self.head[0], yaw_only(self.head[1]))  # solver restarting: follow the head
            poses = {k: pmul(frame, p) for k, p in self.carry.items()}
        else:
            return None
        if self.to_raw:
            poses = {k: pmul(self.to_raw, p) for k, p in poses.items()}
        return poses

    def stream(self):
        targets = [c for c in self.conns if c.kind == "rpc" and c.streaming]
        if not targets:
            return
        poses = self.output_poses()
        if not poses:
            return
        settings = time.monotonic() - self.last_settings > 5
        if settings:
            self.last_settings = time.monotonic()
        msg = bundle([tracker_data(n, p) for n, p in poses.items()], settings=settings)
        for c in targets:
            self.send(c, msg)
        self.sent += 1

    # -- main loop ----------------------------------------------------------------------------
    def write_status(self, rate):
        now = time.monotonic()
        st = {"pid": os.getpid(), "wivrn": any(c.kind == "rpc" and c.streaming for c in self.conns),
              "feeder": self.raw_head is not None, "rate": rate,
              "data": now - self.trackers_time < STALE, "time": time.time()}
        tmp = STATUSFILE.with_suffix(".tmp")
        tmp.write_text(json.dumps(st))
        tmp.replace(STATUSFILE)

    def run(self):
        self.listen()
        last_status, last_sent = time.monotonic(), 0
        while self.running:
            for key, _ in self.sel.select(timeout=0.5):
                what, arg = key.data
                if what == "listen":
                    self.accept(key.fileobj, arg)
                elif what == "conn":
                    self.read(arg)
                else:
                    self.on_udp()
            now = time.monotonic()
            if now - last_status >= 1:
                self.write_status(round((self.sent - last_sent) / (now - last_status)))
                last_status, last_sent = now, self.sent


def running_pid():
    try:
        pid = int(PIDFILE.read_text())
        os.kill(pid, 0)
        return pid
    except (OSError, ValueError):
        return None


def main():
    if "--stop" in sys.argv:
        pid = running_pid()
        if pid:
            os.kill(pid, signal.SIGTERM)
        return
    if running_pid():
        sys.exit("already running")
    srv = Server()
    PIDFILE.write_text(str(os.getpid()))

    def stop(*_):
        srv.running = False
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        srv.run()
    finally:
        srv.close()
        for f in (PIDFILE, STATUSFILE):
            try:
                if f != PIDFILE or f.read_text().strip() == str(os.getpid()):
                    f.unlink()
            except OSError:
                pass
        log("stopped")


if __name__ == "__main__":
    main()
