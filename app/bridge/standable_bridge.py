#!/usr/bin/env python3
"""Standable bridge: run Standable on WiVRn and send its trackers to VRChat over OSC.

Default (no SteamVR):
    WiVRn --legwork-xr--> standable-host (loads Standable's driver, plays SteamVR's part)
                          Standable's driver + its Wine helper estimate the body
    standable-host --> Standable's trackers --> OSC --> VRChat
    Standable.exe (settings window) runs on fakevr/ (a stand-in vrclient.so fed by the host)

With --steamvr (the old way):
    WiVRn --legwork-xr--> [legworkbridge SteamVR driver] -> SteamVR -> Standable
    standable-reader <-- Standable's trackers --> OSC --> VRChat

Usage:
    python3 standable_bridge.py            run the bridge (no SteamVR)
    python3 standable_bridge.py --window   reopen Standable's window for a running bridge
    python3 standable_bridge.py --status   also print "@status {json}" once a second (for the tray app)
    python3 standable_bridge.py --trackers send real trackers through WiVRn (wivrn_trackers.py) instead of OSC
    python3 standable_bridge.py --steamvr  run through SteamVR instead
    python3 standable_bridge.py --setup    register the drivers and configure SteamVR (--steamvr only)
    python3 standable_bridge.py --undo     put SteamVR/OpenVR configs back as they were

Stop Legwork while this runs: both would send the same OSC trackers.
"""
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import legwork as L  # noqa: E402  (shared: WiVRn reader, playspace handling, OSC)

STANDABLE_APPID = "2370570"
STANDABLE_DIRNAME = "Standable Full Body Estimation"


def steam_roots():
    """Steam installs, native first (Debian/Ubuntu's ~/.steam links, Arch's ~/.local/share)."""
    home = Path.home()
    roots = []
    for c in (home / ".local/share/Steam", home / ".steam/steam", home / ".steam/root",
              home / ".var/app/com.valvesoftware.Steam/.local/share/Steam"):
        try:
            r = c.resolve()
        except OSError:
            continue
        if (r / "steamapps").is_dir() and r not in roots:
            roots.append(r)
    return roots


def library_dirs(root):
    """The Steam library folders of one install (games can live on other drives)."""
    libs = [root]
    try:
        text = (root / "steamapps/libraryfolders.vdf").read_text(errors="replace")
    except OSError:
        return libs
    import re
    for m in re.finditer(r'"path"\s+"([^"]+)"', text):
        p = Path(m.group(1).replace("\\\\", "\\"))
        if (p / "steamapps").is_dir() and p.resolve() not in [l.resolve() for l in libs]:
            libs.append(p)
    return libs


def find_standable():
    """-> (steam root, library holding Standable, Standable's install dir)."""
    roots = steam_roots()
    for root in roots:
        for lib in library_dirs(root):
            d = lib / "steamapps/common" / STANDABLE_DIRNAME
            if (d / "bin/linux64/driver_standable.so").exists():
                return root, lib, d
    root = roots[0] if roots else Path.home() / ".local/share/Steam"
    return root, root, root / "steamapps/common" / STANDABLE_DIRNAME


def find_app(root, dirname):
    for lib in library_dirs(root):
        d = lib / "steamapps/common" / dirname
        if d.is_dir():
            return d
    return root / "steamapps/common" / dirname


STEAM, STANDABLE_LIB, STANDABLE = find_standable()
STEAMVR = find_app(STEAM, "SteamVR")
COMPAT = STANDABLE_LIB / "steamapps/compatdata" / STANDABLE_APPID  # Standable's Wine prefix


def find_proton():
    """The Proton Steam last ran Standable with (recorded in its prefix), else the best one around."""
    try:
        for line in (COMPAT / "config_info").read_text(errors="replace").splitlines():
            if line.endswith("/files/share/fonts/"):
                p = Path(line[: -len("/files/share/fonts/")]) / "proton"
                if p.exists():
                    return p
    except OSError:
        pass
    found = []
    for lib in library_dirs(STEAM):
        found += sorted((lib / "steamapps/common").glob("Proton*/proton"))
    found += sorted((STEAM / "compatibilitytools.d").glob("*/proton"))
    found.sort(key=lambda p: ("Experimental" not in p.parent.name, "Hotfix" in p.parent.name))
    return found[0] if found else None
DRIVER_DIR = HERE / "driver/legworkbridge"
READER = HERE / "standable-reader"
HOST = HERE / "host/standable-host"
FAKEVR = HERE / "fakevr"
USE_STEAMVR = "--steamvr" in sys.argv
LOGDIR = Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local/state")) / "legwork"
PIDFILE = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / "legwork-standable-bridge.pid"
VRPATH = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "openvr/openvrpaths.vrpath"
VRSETTINGS = STEAM / "config/steamvr.vrsettings"
BACKUP = HERE / "backup"
DRIVER_ADDR = ("127.0.0.1", 47290)
TRACKERS_ADDR = ("127.0.0.1", 47291)  # wivrn_trackers.py
USE_TRACKERS = "--trackers" in sys.argv

# Standable's tracker serials -> Legwork/OSC names
NAMES = {"Hips": "hips", "Chest": "chest", "Foot Left": "left_foot", "Foot Right": "right_foot",
         "Knee Left": "left_knee", "Knee Right": "right_knee",
         "Elbow Left": "left_elbow", "Elbow Right": "right_elbow"}


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


# ----------------------------------------------------------------------------- setup

def read_json(p, default):
    try:
        return json.loads(Path(p).read_text())
    except (OSError, ValueError):
        return default


def setup():
    BACKUP.mkdir(exist_ok=True)
    for src, name in ((VRPATH, "openvrpaths.vrpath.orig"), (VRSETTINGS, "steamvr.vrsettings.orig")):
        if src.exists() and not (BACKUP / name).exists():
            shutil.copy2(src, BACKUP / name)
    d = read_json(VRPATH, {"runtime": [], "version": 1})
    ext = d.get("external_drivers") or []
    for x in (str(DRIVER_DIR), str(STANDABLE)):
        if x not in ext:
            ext.append(x)
    d["external_drivers"] = ext
    VRPATH.write_text(json.dumps(d, indent=1))
    s = read_json(VRSETTINGS, {})
    s.setdefault("steamvr", {}).update({
        "forcedDriver": "legworkbridge", "activateMultipleDrivers": True, "requireHmd": True,
        "enableHomeApp": False, "showMirrorView": False, "startDashboardFromAppLaunch": False})
    s.setdefault("driver_lighthouse", {})["enable"] = False
    VRSETTINGS.parent.mkdir(parents=True, exist_ok=True)
    VRSETTINGS.write_text(json.dumps(s, indent=3))
    ensure_room()
    log("SteamVR is set up for the bridge (drivers registered, virtual headset selected).")
    log(f"In Steam, set Standable's launch options to:  VR_OVERRIDE={STEAMVR} %command%")


CHAPERONE = STEAM / "config/chaperone_info.vrchap"
UNIVERSE = str(0x4C656777726B)   # the bridge driver's universe id


def ensure_room():
    """Give the virtual headset a room, or SteamVR keeps running its room setup wizard
    (two copies ate a CPU core each, drawing into a headset nobody sees)."""
    d = read_json(CHAPERONE, {"jsonid": "chaperone_info", "universes": [], "version": 5})
    if any(u.get("universeID") == UNIVERSE for u in d.get("universes", [])):
        return
    d.setdefault("universes", []).append({
        "universeID": UNIVERSE, "time": time.strftime("%a %b %d %H:%M:%S %Y"),
        "collision_bounds": [], "play_area": [3.0, 3.0],
        "seated": {"translation": [0.0, 0.0, 0.0], "yaw": 0.0},
        "standing": {"translation": [0.0, 0.0, 0.0], "yaw": 0.0}})
    CHAPERONE.write_text(json.dumps(d, indent=3))
    log("gave the virtual headset a room so SteamVR skips its room setup wizard")


def clear_safe_mode():
    """SteamVR blocks drivers ('safe mode') after it was shut down abruptly; unblock ours."""
    s = read_json(VRSETTINGS, None)
    if not s:
        return
    changed = False
    for key in ("driver_legworkbridge", "driver_standable"):
        sec = s.setdefault(key, {})
        if sec.get("blocked_by_safe_mode") or not sec.get("enable", True):
            sec["blocked_by_safe_mode"] = False
            sec["enable"] = True
            changed = True
    if changed:
        VRSETTINGS.write_text(json.dumps(s, indent=3))
        log("SteamVR had blocked the bridge/Standable drivers (safe mode); unblocked them")


def standable_running():
    # Wine names the process after the .exe; the Proton wrappers are named python3/steam.exe
    return subprocess.run(["pgrep", "-x", "Standable.exe"], capture_output=True).returncode == 0


def helper_running():
    return subprocess.run(["pgrep", "-f", r"ignition_server\.exe"], capture_output=True).returncode == 0


def log_file(name):
    LOGDIR.mkdir(parents=True, exist_ok=True)
    return LOGDIR / name


def bridge_pid():
    try:
        pid = int(PIDFILE.read_text())
        os.kill(pid, 0)
        return pid if pid != os.getpid() else None
    except (OSError, ValueError):
        return None


# ----------------------------------------------------------------------------- VRChat auto-calibration
# Standable's auto-calibration reads VRChat's log (%UserProfile%\AppData\LocalLow\VRChat\VRChat)
# and needs VRChat's IK debug logging and one-handed calibration on. Under Proton, Standable and
# VRChat have separate Wine prefixes: Standable looks for the log in its own prefix, and its
# "Set Recommended VRChat Settings" button writes into its own prefix's registry. Bridge both.

VRCHAT_APPID = "438100"
VRC_KEY = "[Software\\\\VRChat\\\\VRChat]"
LOCALLOW = Path("drive_c/users/steamuser/AppData/LocalLow/VRChat")


def vrchat_compat():
    for lib in library_dirs(STEAM):
        c = lib / "steamapps/compatdata" / VRCHAT_APPID
        if (c / "pfx/user.reg").exists():
            return c
    return None


def reg_values(text):
    """-> {name: line} for the values under VRChat's key in a Wine user.reg."""
    out, inside = {}, False
    for line in text.splitlines():
        if line.startswith("["):
            inside = line.split(" ")[0] == VRC_KEY
        elif inside and line.startswith('"') and "=" in line:
            out[line.split("=", 1)[0]] = line
    return out


def prefix_busy(compat):
    """Anything (VRChat, its wineserver) still running in this prefix? It would overwrite user.reg."""
    want = (f"STEAM_COMPAT_DATA_PATH={compat}".encode(), f"WINEPREFIX={compat / 'pfx'}".encode())
    for d in Path("/proc").glob("[0-9]*"):
        try:
            env = (d / "environ").read_bytes().split(b"\0")
        except OSError:
            continue
        if any(w in env or (w + b"/") in env for w in want):
            return True
    return False


def link_vrchat_logs(vrc):
    mine, theirs = COMPAT / "pfx" / LOCALLOW, vrc / "pfx" / LOCALLOW
    if not theirs.is_dir() or mine.is_symlink() and mine.exists():
        return
    try:
        if mine.is_symlink():          # broken link
            mine.unlink()
        elif mine.exists():
            if any(mine.rglob("*")):   # Standable's prefix has its own VRChat folder: leave it
                return
            shutil.rmtree(mine)
        mine.parent.mkdir(parents=True, exist_ok=True)
        mine.symlink_to(theirs)
        log("linked VRChat's log folder into Standable's prefix (for auto-calibration)")
    except OSError as e:
        log(f"couldn't link VRChat's log folder for auto-calibration: {e}")


def sync_vrchat_settings(vrc):
    """Copy the settings Standable's "Set Recommended VRChat Settings" wrote into VRChat's prefix.
    Returns True when nothing is left to do."""
    try:
        want = reg_values((COMPAT / "pfx/user.reg").read_text(errors="replace"))
        reg = vrc / "pfx/user.reg"
        text = reg.read_text(errors="replace")
    except OSError:
        return True
    have = reg_values(text)
    if not want or not have:           # button never pressed, or VRChat never ran
        return True
    todo = {k: v for k, v in want.items() if have.get(k) != v}
    if not todo:
        return True
    if prefix_busy(vrc):
        return False                   # try again once VRChat has closed
    lines, inside, done = text.split("\n"), False, set()
    for i, line in enumerate(lines):
        if line.startswith("["):
            inside = line.split(" ")[0] == VRC_KEY
        elif inside and line.split("=", 1)[0] in todo:
            lines[i] = todo[line.split("=", 1)[0]]
            done.add(line.split("=", 1)[0])
    rest = [v for k, v in todo.items() if k not in done]
    if rest:
        at = next(i for i, l in enumerate(lines) if l.split(" ")[0] == VRC_KEY) + 1
        while at < len(lines) and lines[at].startswith("#"):
            at += 1
        lines[at:at] = rest
    if prefix_busy(vrc):
        return False
    backup = reg.with_name("user.reg.before-legwork")
    if not backup.exists():
        shutil.copy2(reg, backup)
    tmp = reg.with_name("user.reg.legwork-tmp")
    tmp.write_text("\n".join(lines))
    shutil.copystat(reg, tmp)
    os.replace(tmp, reg)
    log("applied Standable's recommended VRChat settings to VRChat ("
        + ", ".join(k.strip('"').rsplit("_h", 1)[0] for k in todo) + ")")
    return True


def vrchat_autocal_loop():
    vrc = vrchat_compat()
    if not vrc or not (COMPAT / "pfx").is_dir():
        return
    link_vrchat_logs(vrc)
    waiting = False
    while True:
        if sync_vrchat_settings(vrc):
            waiting = False
        elif not waiting:
            waiting = True
            log("Standable's recommended VRChat settings aren't in VRChat yet; "
                "they'll be applied after VRChat closes (needed for auto-calibration)")
        time.sleep(30)


def undo():
    for name, dst in (("openvrpaths.vrpath.orig", VRPATH), ("steamvr.vrsettings.orig", VRSETTINGS)):
        if (BACKUP / name).exists():
            shutil.copy2(BACKUP / name, dst)
            log(f"restored {dst}")


# ----------------------------------------------------------------------------- bridge

class Bridge:
    def __init__(self):
        self.store = L.Store()
        self.osc = L.OscOut(self.store)
        self.lock = threading.Lock()
        self.space = L.IDENTITY_POSE
        self.head_stage = None
        self.head_time = 0.0
        self.playspace_moved = False
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.running = True
        self.sent = 0
        self.runtime = read_json(VRPATH, {}).get("runtime", [])  # what VRChat uses (xrizer)
        self.host_up = False
        self.host_proc = None
        self.live = set()  # OSC tracker names forwarded since the last status line
        self.xr_proc = None

    log = staticmethod(log)
    room_transform = L.App.room_transform  # same room frame as Legwork (saved room_ref)

    # -- keep VRChat on xrizer: SteamVR must never take over the default runtime --------
    def ensure_drivers(self):
        """WiVRn rewrites openvrpaths.vrpath when it starts and drops external drivers."""
        d = read_json(VRPATH, None)
        if d is None:
            return False
        ext = d.get("external_drivers") or []
        missing = [x for x in (str(DRIVER_DIR), str(STANDABLE)) if x not in ext]
        if missing:
            d["external_drivers"] = ext + missing
            VRPATH.write_text(json.dumps(d, indent=1))
            log("re-registered the bridge and Standable drivers (WiVRn had removed them)")
        return bool(missing)

    def guard_runtime(self):
        while self.running:
            self.ensure_drivers()
            d = read_json(VRPATH, None)
            if d is not None and self.runtime and d.get("runtime") != self.runtime:
                d["runtime"] = self.runtime
                VRPATH.write_text(json.dumps(d, indent=1))
                log("SteamVR tried to become the default OpenVR runtime; switched it back to "
                    f"{self.runtime[0]} so VRChat keeps using WiVRn")
            time.sleep(2)

    def watch_standable(self):
        """Keep SteamVR + Standable alive. Standable's body solver (ignition_server.exe) has a
        crash after ~45-60 min, and its launcher won't respawn it after a long run; SteamVR can
        also abort when the PC stalls. Either way: restart SteamVR and Standable."""
        bad = 0
        last_restart = time.time()
        while self.running and not USE_STEAMVR:
            time.sleep(5)
            if self.host_up and time.time() - last_restart > 60 and not helper_running():
                bad += 1
                if bad == 4:
                    log("Standable's body solver helper is gone (body frozen); restarting the solver")
                    self.stop_host()
                    bad, last_restart = 0, time.time()
            else:
                bad = 0
        while self.running:
            time.sleep(5)
            if time.time() - last_restart < 60:      # give a fresh start time to come up
                continue
            server = self.steamvr_running()
            if not server:
                why = "SteamVR stopped"
            elif not standable_running():
                why = "Standable closed"
            elif not helper_running():
                why = "Standable's body solver crashed (body frozen)"
            else:
                bad = 0
                continue
            bad += 1
            if bad == 3:
                log(f"{why}; restarting SteamVR and Standable (about 30 s)...")
                self.restart_all()
                bad = 0
                last_restart = time.time()

    def restart_all(self):
        """Full clean restart. Frozen Standable keeps SteamVR from quitting, so close it first."""
        for name in ("Standable.exe",):
            subprocess.run(["pkill", "-TERM", "-x", name], capture_output=True)
        for pat in (r"/proton run \./Standable\.exe$", r"steam\.exe \./Standable\.exe$"):
            subprocess.run(["pkill", "-f", pat], capture_output=True)
        subprocess.run(["pkill", "-TERM", "-x", "vrmonitor"], capture_output=True)
        for _ in range(15):
            if not self.steamvr_running():
                break
            time.sleep(1)
        for name in ("vrserver", "vrcompositor", "vrdashboard", "vrwebhelper", "vrmonitor"):
            subprocess.run(["pkill", "-KILL", "-x", name], capture_output=True)
        subprocess.run(["pkill", "-KILL", "-x", "steamvr_room_se"], capture_output=True)
        proton = find_proton()
        wineserver = proton.parent / "files/bin/wineserver" if proton else None
        if wineserver and wineserver.exists():
            subprocess.run([str(wineserver), "-k"], capture_output=True, timeout=20,
                           env=dict(os.environ, WINEPREFIX=str(COMPAT / "pfx")))
        time.sleep(2)
        clear_safe_mode()
        self.start_steamvr()
        self.start_standable()

    def steamvr_running(self):
        return subprocess.run(["pgrep", "-x", "vrserver"], capture_output=True).returncode == 0

    def start_steamvr(self):
        fixed = self.ensure_drivers()
        ensure_room()
        if not self.steamvr_running():
            clear_safe_mode()
        if self.steamvr_running():
            if fixed:
                log("SteamVR was started without the drivers: close SteamVR and run the bridge again")
            else:
                log("SteamVR is already running")
            return
        log("starting SteamVR with the virtual headset (it opens a small status window)...")
        env = dict(os.environ, VR_OVERRIDE=str(STEAMVR))
        logf = open(log_file("steamvr.log"), "w")
        subprocess.Popen([str(STEAMVR / "bin/vrmonitor.sh")], env=env, stdout=logf, stderr=logf,
                         start_new_session=True)

    def start_standable(self):
        """Start Standable's window the way its own helper runs: Proton directly on its prefix,
        pointed at SteamVR. (Launching it from Steam left it exiting right after start.)"""
        if standable_running():
            return
        # a Standable that quit (e.g. with SteamVR) can leave its Proton wrapper behind
        for pat in (r"/proton run \./Standable\.exe$", r"steam\.exe \./Standable\.exe$"):
            subprocess.run(["pkill", "-f", pat], capture_output=True)
        proton = find_proton()
        if not proton:
            log("couldn't find Proton to start Standable's window. Install Proton in Steam "
                "(Proton Experimental works); the body tracking works without the window.")
            return
        if not (COMPAT / "pfx").is_dir():
            log("Standable's window needs to be started once from Steam first (so Steam sets up "
                "its Proton prefix); then close it and start Legwork Standable again.")
            return
        # wait until SteamVR / the host answers, so Standable finds the headset straight away
        for _ in range(60):
            if (self.steamvr_running() if USE_STEAMVR else self.host_up):
                break
            time.sleep(1)
        time.sleep(5 if USE_STEAMVR else 1)
        env = dict(os.environ, VR_OVERRIDE=str(STEAMVR if USE_STEAMVR else FAKEVR),
                   SteamAppId="2370570", SteamGameId="2370570",
                   STEAM_COMPAT_DATA_PATH=str(COMPAT),
                   STEAM_COMPAT_CLIENT_INSTALL_PATH=str(STEAM))
        logf = open(log_file("standable.log"), "w")
        subprocess.Popen([str(proton), "run", "./Standable.exe"], cwd=str(STANDABLE), env=env,
                         stdout=logf, stderr=logf, start_new_session=True)
        log("started Standable (its window opens on your desktop)")

    # -- WiVRn -> SteamVR driver ------------------------------------------------------------
    def xr_loop(self):
        env = dict(os.environ)
        active = Path(env.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "openxr/1/active_runtime.json"
        if "XR_RUNTIME_JSON" not in env and not active.exists() and L.WIVRN_RUNTIME.exists():
            env["XR_RUNTIME_JSON"] = str(L.WIVRN_RUNTIME)
        env["LEGWORK_LIBMONADO"] = L.find_libmonado(env.get("XR_RUNTIME_JSON") or
                                                    (active.resolve() if active.exists() else L.WIVRN_RUNTIME))
        waiting = False
        while self.running:
            proc = subprocess.Popen([str(L.XR_HELPER), "90"], stdout=subprocess.PIPE,
                                    stderr=subprocess.DEVNULL, text=True, env=env)
            self.xr_proc = proc
            got = False
            for line in proc.stdout:
                if not self.running:
                    break
                try:
                    sample = json.loads(line)
                except ValueError:
                    continue
                if not got:
                    got, waiting = True, False
                    log("connected to WiVRn")
                if not sample.get("head"):
                    continue
                self.handle_sample(sample)
            proc.terminate()
            if got:
                log("lost connection to WiVRn")
            elif not waiting:
                log("waiting for WiVRn...")
                waiting = True
            time.sleep(3)

    def handle_sample(self, sample):
        space = self.room_transform(sample.get("stage"))
        h = sample["head"]
        head_stage = ((h[0], h[1], h[2]), L.qnorm(tuple(h[3:7])))
        head = L.pose_mul(space, head_stage)
        ctrls = {}
        for serial, dv in sample.get("devs", {}).items():
            label = (serial + " " + dv.get("name", "")).lower()
            if not dv.get("pose") or not ("controller" in label or " hand" in label):
                continue
            side = "left" if "left" in label else "right" if "right" in label else None
            if side and ("controller" in label or side not in ctrls):
                ctrls[side] = L.pose_mul(space, (tuple(dv["pose"][:3]), L.qnorm(tuple(dv["pose"][3:7]))))

        def fmt(p):
            return " ".join(f"{v:.5f}" for v in (*p[0], *p[1]))
        msg = "H " + fmt(head)
        for side, tag in (("left", "L"), ("right", "R")):
            c = ctrls.get(side)
            msg += f" {tag} 1 " + fmt(c) if c else f" {tag} 0 0 0 0 0 0 0 1"
        try:
            self.sock.sendto(msg.encode(), DRIVER_ADDR)
        except OSError:
            pass
        with self.lock:
            self.space, self.head_stage, self.head_time = space, head_stage, time.monotonic()
        if USE_TRACKERS:
            self.to_trackers({"h": [*head_stage[0], *head_stage[1]]})

    def to_trackers(self, msg):
        try:
            self.sock.sendto(json.dumps(msg).encode(), TRACKERS_ADDR)
        except OSError:
            pass

    # -- Standable's trackers -> VRChat ------------------------------------------------------
    def host_loop(self):
        """Run standable-host and forward its trackers; restart it whenever it stops (Standable's
        helper crashes after ~an hour, which takes the host down with it)."""
        hostlog = log_file("host.log")
        while self.running:
            if self.port_taken():
                log("UDP port 47290 is in use: SteamVR with the bridge driver is probably still "
                    "running. Close SteamVR (its status window) so the bridge can work without it.")
                while self.running and self.port_taken():
                    time.sleep(3)
                continue
            with open(hostlog, "w") as errf:
                proc = subprocess.Popen([str(HOST), str(STANDABLE), "90"], stdout=subprocess.PIPE,
                                        stderr=errf, text=True, start_new_session=True)
            self.host_proc = proc
            started = time.time()
            seen = set()
            for line in proc.stdout:
                if not self.running:
                    break
                try:
                    d = json.loads(line)
                except ValueError:
                    continue
                if not self.host_up:
                    self.host_up = True
                    log("Standable's body solver is running (no SteamVR)")
                self.forward(d.get("trackers", {}), seen)
            self.host_up = False
            if not self.running:
                break
            proc.wait()
            tail = [l.strip() for l in hostlog.read_text(errors="replace").splitlines()[-4:] if l.strip()]
            log(f"Standable's body solver stopped after {int(time.time() - started)} s"
                + (f" ({tail[-1][:120]})" if tail else "") + "; restarting it")
            time.sleep(3)

    def stop_host(self):
        proc = getattr(self, "host_proc", None)
        if proc and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(8)
            except subprocess.TimeoutExpired:
                proc.kill()

    @staticmethod
    def port_taken():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind(DRIVER_ADDR)
            return False
        except OSError:
            return True
        finally:
            s.close()

    def reader_loop(self):
        env = dict(os.environ, VR_OVERRIDE=str(STEAMVR))
        announced = False
        while self.running:
            proc = subprocess.Popen([str(READER), "90"], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                    text=True, env=env)
            seen = set()
            for line in proc.stdout:
                if not self.running:
                    break
                try:
                    d = json.loads(line)
                except ValueError:
                    continue
                if not announced:
                    log("connected to SteamVR; reading Standable's trackers")
                    announced = True
                self.forward(d.get("trackers", {}), seen)
            proc.terminate()
            err = proc.stderr.read().strip() if proc.stderr else ""
            if self.running:
                if err and "VR_Init failed" in err:
                    pass  # SteamVR still starting
                announced = False
                time.sleep(2)

    def forward(self, trackers, seen):
        with self.lock:
            space, head_stage, fresh = self.space, self.head_stage, time.monotonic() - self.head_time < 0.5
        if not fresh:
            return  # no headset data: don't drive VRChat with stale poses
        back = L.pose_inv(space)
        out = {}
        for serial, t in trackers.items():
            name = NAMES.get(serial)
            if not name or not t.get("pose"):
                continue
            p = t["pose"]
            out[name] = L.pose_mul(back, ((p[0], p[1], p[2]), L.qnorm(tuple(p[3:7]))))
            self.live.add(name)
            if serial not in seen:
                seen.add(serial)
                log(f"tracker {serial} -> " + ("WiVRn tracker" if USE_TRACKERS else f"OSC {L.OSC_INDEX[name]}"))
        if out:
            if USE_TRACKERS:
                self.to_trackers({"t": {k: [*v[0], *v[1]] for k, v in out.items()}})
            else:
                self.osc.send(out, head_stage)
            self.sent += 1

    def status_loop(self):
        """Machine-readable state for the tray app, once a second."""
        last, last_t = self.sent, time.monotonic()
        while self.running:
            time.sleep(1)
            now = time.monotonic()
            with self.lock:
                head = now - self.head_time < 1.0
            live, self.live = self.live, set()
            st = {"wivrn": head, "solver": self.host_up, "standable": standable_running(),
                  "rate": round((self.sent - last) / (now - last_t)), "trackers": sorted(live)}
            last, last_t = self.sent, now
            print("@status " + json.dumps(st), flush=True)

    def restart_solver(self):
        log("restarting Standable's body solver (asked to)")
        self.stop_host()

    def run(self):
        need = [READER, DRIVER_DIR / "bin/linux64/driver_legworkbridge.so"] if USE_STEAMVR else \
            [HOST, FAKEVR / "bin/linux64/vrclient.so"]
        if not all(p.exists() for p in need):
            sys.exit("build first: see bridge/README.md")
        if not (STANDABLE / "bin/linux64/driver_standable.so").exists():
            sys.exit("Standable isn't installed: install \"Standable: Full Body Estimation\" in Steam, "
                     "start it from Steam once, then try again.")
        other = bridge_pid()
        if other:
            sys.exit(f"the bridge is already running (pid {other}); use --window to reopen Standable's window")
        PIDFILE.write_text(str(os.getpid()))
        if subprocess.run(["pgrep", "-f", "legwork.py"], capture_output=True).returncode == 0:
            log("WARNING: Legwork is running too. Stop it (Ctrl+C) or VRChat gets two sets of trackers.")
        for sig in (signal.SIGTERM, signal.SIGHUP):  # SIGHUP: its terminal window was closed
            signal.signal(sig, lambda *a: sys.exit(0))
        if not USE_STEAMVR:  # SIGUSR1: restart the body solver (the tray app's "Restart solver")
            signal.signal(signal.SIGUSR1, lambda *a: threading.Thread(target=self.restart_solver,
                                                                       daemon=True).start())
        if "--status" in sys.argv:
            import ctypes  # run by the tray app: stop when it goes away
            ctypes.CDLL(None).prctl(1, signal.SIGTERM)  # PR_SET_PDEATHSIG
            threading.Thread(target=self.status_loop, daemon=True).start()
        loops = (self.guard_runtime, self.xr_loop, self.reader_loop) if USE_STEAMVR else \
            (self.xr_loop, self.host_loop)
        for target in loops:
            threading.Thread(target=target, daemon=True).start()
        if USE_STEAMVR:
            self.start_steamvr()
        threading.Thread(target=vrchat_autocal_loop, daemon=True).start()
        if "--no-standable" not in sys.argv:
            threading.Thread(target=self.start_standable, daemon=True).start()
            threading.Thread(target=self.watch_standable, daemon=True).start()
        log("bridge running. Ctrl+C to stop.")
        last = 0
        try:
            while True:
                time.sleep(10)
                if self.sent == last:
                    log("no trackers sent in the last 10 s (waiting for WiVRn" + (", SteamVR" if USE_STEAMVR else "") + " or Standable)")
                last = self.sent
        except KeyboardInterrupt:
            pass
        finally:
            self.running = False
            if PIDFILE.exists() and PIDFILE.read_text().strip() == str(os.getpid()):
                PIDFILE.unlink()
            if self.xr_proc and self.xr_proc.poll() is None:
                self.xr_proc.terminate()
            if USE_STEAMVR:
                log("stopped. SteamVR keeps running; close it from its status window when done.")
            else:
                log("stopping Standable...")
                subprocess.run(["pkill", "-TERM", "-x", "Standable.exe"], capture_output=True)
                self.stop_host()
                log("stopped.")


if __name__ == "__main__":
    if "--setup" in sys.argv:
        setup()
    elif "--undo" in sys.argv:
        undo()
    elif "--window" in sys.argv:
        if not bridge_pid():
            sys.exit("the bridge isn't running")
        b = Bridge.__new__(Bridge)
        b.host_up = True
        b.start_standable()
    else:
        Bridge().run()
