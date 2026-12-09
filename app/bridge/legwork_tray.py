#!/usr/bin/env python3
"""Legwork Standable tray app: runs the bridge in the background with a tray icon and a small window.

Closing the window keeps it running in the tray; right-click the tray icon to quit.
Starting it again while it runs just brings its window back.

    python3 legwork_tray.py            start (shows the window)
    python3 legwork_tray.py --hidden   start in the tray only (used for start at login)
"""
import json
import os
import signal
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

from PySide6.QtCore import QObject, QProcess, QProcessEnvironment, Qt, QTimer, Signal
from PySide6.QtGui import QAction, QColor, QFont, QIcon, QPainter, QPixmap, QTextCursor
from PySide6.QtNetwork import QLocalServer, QLocalSocket
from PySide6.QtWidgets import (QApplication, QButtonGroup, QCheckBox, QFrame, QGridLayout, QHBoxLayout,
                               QLabel, QMenu, QMessageBox, QPlainTextEdit, QPushButton, QRadioButton,
                               QSystemTrayIcon, QTabWidget, QVBoxLayout, QWidget)

HERE = Path(__file__).resolve().parent
BRIDGE = HERE / "standable_bridge.py"
TRACKER_SERVER = HERE / "wivrn_trackers.py"
LAUNCHER = HERE / "legwork-standable"
APP_NAME = "Legwork Standable"
CONFIG = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "legwork"
SETTINGS_FILE = CONFIG / "tray.json"
AUTOSTART = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "autostart/legwork-standable.desktop"
LOGDIR = Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local/state")) / "legwork"
RUNTIME = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp"))
PIDFILE = RUNTIME / "legwork-standable-bridge.pid"
TRACKER_PID = RUNTIME / "legwork-trackers.pid"
TRACKER_STATUS = RUNTIME / "legwork-trackers.json"
SOCKET_NAME = f"legwork-standable-tray-{os.getuid()}"

DEFAULTS = {"output": "osc", "start_hidden": False, "open_standable": True, "notify": True, "auto_restart": True,
            "told_tray": False}

GREEN, AMBER, RED, GREY = "#3fb950", "#d29922", "#f85149", "#8b949e"


def load_settings():
    try:
        return {**DEFAULTS, **json.loads(SETTINGS_FILE.read_text())}
    except (OSError, ValueError):
        return dict(DEFAULTS)


def save_settings(s):
    CONFIG.mkdir(parents=True, exist_ok=True)
    SETTINGS_FILE.write_text(json.dumps(s, indent=1))


def app_icon():
    for p in (HERE / "legwork-standable.svg", HERE.parent / "packaging/icon/legwork-standable.svg"):
        if p.exists():
            return QIcon(str(p))
    icon = QIcon.fromTheme("legwork-standable")
    return icon if not icon.isNull() else QIcon.fromTheme("input-gaming")


def badge(base, color):
    """The app icon with a small status dot in the corner, for the tray."""
    pm = base.pixmap(64, 64)
    if pm.isNull():
        pm = QPixmap(64, 64)
        pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing)
    p.setPen(QColor("#1e1e1e"))
    p.setBrush(QColor(color))
    p.drawEllipse(38, 38, 24, 24)
    p.end()
    return QIcon(pm)


def pid_alive(pidfile):
    try:
        pid = int(pidfile.read_text().strip())
        os.kill(pid, 0)
        return pid
    except (OSError, ValueError):
        return None


def tracker_status():
    """The tracker server's status, or None if it isn't running."""
    if not pid_alive(TRACKER_PID):
        return None
    try:
        st = json.loads(TRACKER_STATUS.read_text())
        return st if time.time() - st.get("time", 0) < 5 else {}
    except (OSError, ValueError):
        return {}


class WiVRn:
    """Restart WiVRn's server / drop the headset connection, for whichever WiVRn is in use."""
    FLATPAK = "io.github.wivrn.wivrn"

    @staticmethod
    def flatpak():
        sys.path.insert(0, str(HERE))
        from wivrn_trackers import native_wivrn
        return not native_wivrn() and shutil.which("flatpak") is not None

    @classmethod
    def cmd(cls, tool):
        return ["flatpak", "run", f"--command={tool}", cls.FLATPAK] if cls.flatpak() else [tool]

    @staticmethod
    def running():
        return subprocess.run(["pgrep", "-x", "wivrn-server"], capture_output=True).returncode == 0

    @classmethod
    def wait(cls, up, seconds):
        end = time.time() + seconds
        while time.time() < end:
            if cls.running() == up:
                return True
            time.sleep(0.5)
        return cls.running() == up

    @classmethod
    def restart(cls, say):
        if cls.running():
            say("Stopping WiVRn...")
            subprocess.run(cls.cmd("wivrnctl") + ["stop-server"], capture_output=True, timeout=20)
            if not cls.wait(False, 15):
                subprocess.run(["pkill", "-TERM", "-x", "wivrn-server"], capture_output=True)
                if not cls.wait(False, 8):
                    say("WiVRn didn't stop; close it from its window.")
                    return
        LOGDIR.mkdir(parents=True, exist_ok=True)
        with open(LOGDIR / "wivrn-server.log", "w") as logf:
            subprocess.Popen(cls.cmd("wivrn-server"), stdout=logf, stderr=subprocess.STDOUT,
                             stdin=subprocess.DEVNULL, start_new_session=True)
        if cls.wait(True, 20):
            say("WiVRn restarted. In the headset, press Connect in WiVRn, then start VRChat.")
        else:
            say(f"WiVRn didn't start again; see {LOGDIR / 'wivrn-server.log'} or start it from its window.")


class Relay(QObject):
    """Carries messages from worker threads to the UI thread."""
    message = Signal(str)


def other_bridge():
    """pid of a bridge this app didn't start (e.g. one running in a terminal), or None."""
    try:
        pid = int(PIDFILE.read_text().strip())
        os.kill(pid, 0)
        return pid
    except (OSError, ValueError):
        return None


class Dot(QLabel):
    def __init__(self):
        super().__init__()
        self.setFixedSize(12, 12)
        self.set(GREY)

    def set(self, color):
        self.setStyleSheet(f"background:{color}; border-radius:6px;")


class Window(QWidget):
    def __init__(self, app):
        super().__init__()
        self.app = app
        self.setWindowTitle(APP_NAME)
        self.setWindowIcon(app.icon)
        self.setMinimumSize(380, 420)
        lay = QVBoxLayout(self)

        head = QHBoxLayout()
        logo = QLabel()
        logo.setPixmap(app.icon.pixmap(40, 40))
        head.addWidget(logo)
        titles = QVBoxLayout()
        t = QLabel(APP_NAME)
        f = QFont()
        f.setPointSize(f.pointSize() + 3)
        f.setBold(True)
        t.setFont(f)
        self.summary = QLabel("Starting...")
        self.summary.setWordWrap(True)
        titles.addWidget(t)
        titles.addWidget(self.summary)
        head.addLayout(titles, 1)
        lay.addLayout(head)

        tabs = QTabWidget()
        lay.addWidget(tabs, 1)

        # -- status
        st = QWidget()
        sl = QVBoxLayout(st)
        grid = QGridLayout()
        self.rows = {}
        for i, (key, label) in enumerate((("wivrn", "Headset (WiVRn)"), ("solver", "Body solver"),
                                          ("standable", "Standable window"), ("link", "Tracker link in WiVRn"),
                                          ("vrchat", "Trackers to VRChat"))):
            d, name, val = Dot(), QLabel(label), QLabel("-")
            val.setStyleSheet(f"color:{GREY}")
            grid.addWidget(d, i, 0)
            grid.addWidget(name, i, 1)
            grid.addWidget(val, i, 2, Qt.AlignRight)
            self.rows[key] = (d, val, name)
        grid.setColumnStretch(1, 1)
        sl.addLayout(grid)
        self.link_hint = QLabel("WiVRn only picks up the trackers when it starts a new session: "
                                "restart WiVRn, press Connect in the headset, then start VRChat.")
        self.link_hint.setWordWrap(True)
        self.link_hint.setStyleSheet(f"color:{AMBER}")
        self.link_box = QFrame()
        lb = QVBoxLayout(self.link_box)
        lb.setContentsMargins(0, 0, 0, 0)
        lb.addWidget(self.link_hint)
        lbb = QHBoxLayout()
        b_rs = QPushButton("Restart WiVRn")
        b_rs.setToolTip("Stops and starts WiVRn's server; press Connect in the headset afterwards.")
        b_rs.clicked.connect(app.restart_wivrn)
        lbb.addWidget(b_rs)
        lb.addLayout(lbb)
        self.link_box.hide()
        sl.addWidget(self.link_box)
        self.conflict = QFrame()
        cl = QVBoxLayout(self.conflict)
        cl.setContentsMargins(0, 8, 0, 0)
        cmsg = QLabel("Another copy of the bridge is already running (probably in a terminal). "
                      "Stop it so this app can take over?")
        cmsg.setWordWrap(True)
        cbtn = QPushButton("Stop the other copy and start here")
        cbtn.clicked.connect(app.take_over)
        cl.addWidget(cmsg)
        cl.addWidget(cbtn)
        self.conflict.hide()
        sl.addWidget(self.conflict)
        sl.addStretch(1)
        hint = QLabel("Closing this window keeps it running in the tray. "
                      "Right-click the tray icon to quit.")
        hint.setWordWrap(True)
        hint.setStyleSheet(f"color:{GREY}")
        sl.addWidget(hint)
        btns = QHBoxLayout()
        self.b_window = QPushButton("Open Standable")
        self.b_window.clicked.connect(app.open_standable)
        self.b_restart = QPushButton("Restart")
        self.b_restart.clicked.connect(app.restart_bridge)
        self.b_toggle = QPushButton("Stop")
        self.b_toggle.clicked.connect(app.toggle)
        for b in (self.b_window, self.b_restart, self.b_toggle):
            btns.addWidget(b)
        sl.addLayout(btns)
        tabs.addTab(st, "Status")

        # -- settings
        se = QWidget()
        el = QVBoxLayout(se)
        s = app.settings
        el.addWidget(QLabel("Send the trackers to VRChat as:"))
        self.r_osc = QRadioButton("OSC trackers (VRChat's OSC)")
        self.r_osc.setToolTip("Works without anything else. VRChat needs OSC enabled.")
        self.r_trk = QRadioButton("SteamVR-style trackers (through WiVRn)")
        self.r_trk.setToolTip("Real tracker devices, like Vive trackers: work in any SteamVR game on "
                              "xrizer/OpenComposite, not only VRChat. Needs a WiVRn restart (one button) after "
                              "switching. Standable can still be restarted any time.")
        group = QButtonGroup(self)
        for r in (self.r_osc, self.r_trk):
            group.addButton(r)
            r.setStyleSheet("margin-left:12px")
            el.addWidget(r)
        (self.r_trk if s["output"] == "trackers" else self.r_osc).setChecked(True)
        self.r_trk.toggled.connect(lambda on: app.set_output("trackers" if on else "osc"))
        line0 = QFrame()
        line0.setFrameShape(QFrame.HLine)
        el.addWidget(line0)
        self.c_login = QCheckBox("Start when I log in")
        self.c_login.setChecked(AUTOSTART.exists())
        self.c_login.toggled.connect(app.set_autostart)
        self.c_hidden = QCheckBox("Start hidden in the tray")
        self.c_open = QCheckBox("Open Standable's window when starting")
        self.c_restart = QCheckBox("Restart the bridge if it stops unexpectedly")
        self.c_notify = QCheckBox("Show notifications")
        for box, key in ((self.c_hidden, "start_hidden"), (self.c_open, "open_standable"),
                         (self.c_restart, "auto_restart"), (self.c_notify, "notify")):
            box.setChecked(bool(s[key]))
            box.toggled.connect(lambda v, k=key: app.set_setting(k, v))
        for w in (self.c_login, self.c_hidden, self.c_open, self.c_restart, self.c_notify):
            el.addWidget(w)
        line = QFrame()
        line.setFrameShape(QFrame.HLine)
        el.addWidget(line)
        for text, slot, tip in (
                ("Restart body solver", app.restart_solver,
                 "Restarts only Standable's solver (fixes a frozen body). Takes ~15 s."),
                ("Restart everything", app.restart_bridge,
                 "Stops and starts the whole bridge, including Standable's window."),
                ("Restart WiVRn", app.restart_wivrn,
                 "Stops and starts WiVRn's server; press Connect in the headset afterwards. Closes VRChat."),
                ("Open log folder", app.open_logs, str(LOGDIR))):
            b = QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(slot)
            el.addWidget(b)
        el.addStretch(1)
        note = QLabel("Body settings (height, calibration, etc.) are in Standable's own window.")
        note.setWordWrap(True)
        note.setStyleSheet(f"color:{GREY}")
        el.addWidget(note)
        tabs.addTab(se, "Settings")

        # -- log
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(2000)
        self.log.setFont(QFont("monospace"))
        tabs.addTab(self.log, "Log")

    def place(self):
        """Bottom-right corner, above the panel, like Discord/Steam's popups."""
        self.adjustSize()
        scr = self.screen() or QApplication.primaryScreen()
        g = scr.availableGeometry()
        w, h = max(self.width(), 380), max(self.height(), 420)
        self.resize(w, h)
        self.move(g.right() - w - 16, g.bottom() - h - 16)

    def closeEvent(self, ev):
        ev.ignore()
        self.hide()
        self.app.hidden_to_tray()


class TrayApp:
    def __init__(self, qapp):
        self.qapp = qapp
        self.settings = load_settings()
        self.icon = app_icon()
        self.proc = None
        self.stopping = False      # we asked the bridge to stop
        self.quitting = False
        self.after_stop = None     # what to do once it has stopped
        self.started_at = 0.0
        self.status = {}
        self.status_time = 0.0
        self.last_err = ""
        self.overall = None

        self.relay = Relay()
        self.relay.message.connect(self.wivrn_message)
        self.wivrn_busy = False
        self.win = Window(self)
        self.tray = QSystemTrayIcon(self.icon)
        self.tray.setToolTip(APP_NAME)
        menu = QMenu()
        self.m_title = QAction(APP_NAME)
        self.m_title.setEnabled(False)
        menu.addAction(self.m_title)
        menu.addSeparator()
        for text, slot in (("Show window", self.show_window), ("Open Standable", self.open_standable),
                           ("Restart body solver", self.restart_solver),
                           ("Restart everything", self.restart_bridge),
                           ("Restart WiVRn", self.restart_wivrn)):
            a = menu.addAction(text)
            a.triggered.connect(slot)
        self.m_toggle = menu.addAction("Stop")
        self.m_toggle.triggered.connect(self.toggle)
        menu.addSeparator()
        menu.addAction("Quit").triggered.connect(self.quit)
        self.menu = menu
        self.tray.setContextMenu(menu)
        self.tray.activated.connect(self.on_tray)
        self.tray.show()

        self.server = QLocalServer()
        QLocalServer.removeServer(SOCKET_NAME)
        self.server.listen(SOCKET_NAME)
        self.server.newConnection.connect(self.on_second_instance)

        self.timer = QTimer()
        self.timer.timeout.connect(self.refresh)
        self.timer.start(1000)

        if "--hidden" in sys.argv or self.settings["start_hidden"]:
            pass
        else:
            self.show_window()
        self.start()

    # -- bridge process ------------------------------------------------------------------------
    def start(self, take_over=False):
        if self.proc:
            return
        pid = other_bridge()
        if pid:
            self.append(f"another bridge is running (pid {pid})")
            self.win.conflict.show()
            self.refresh()
            return
        self.win.conflict.hide()
        self.stopping = False
        self.last_err = ""
        self.status = {}
        p = QProcess()
        p.setProcessChannelMode(QProcess.MergedChannels)
        env = QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONUNBUFFERED", "1")
        p.setProcessEnvironment(env)
        p.setWorkingDirectory(str(HERE))
        p.readyReadStandardOutput.connect(self.on_output)
        p.finished.connect(self.on_finished)
        args = [str(BRIDGE), "--status"]
        if self.settings["output"] == "trackers":
            self.ensure_tracker_server()
            args.append("--trackers")
        if not self.settings["open_standable"]:
            args.append("--no-standable")
        self.proc = p
        self.started_at = time.time()
        self.append("--- starting the bridge ---")
        p.start(sys.executable, args)
        self.refresh()

    def stop(self, then=None):
        self.after_stop = then
        if not self.proc:
            if then:
                then()
            return
        self.stopping = True
        self.proc.terminate()  # SIGTERM: the bridge stops Standable and its solver itself
        QTimer.singleShot(20000, self.force_kill)
        self.refresh()

    def force_kill(self):
        if self.proc and self.stopping:
            self.append("the bridge didn't stop in 20 s; killing it")
            self.proc.kill()

    def on_output(self):
        data = bytes(self.proc.readAllStandardOutput()).decode(errors="replace")
        for line in data.splitlines():
            if line.startswith("@status "):
                try:
                    self.status = json.loads(line[8:])
                    self.status_time = time.monotonic()
                except ValueError:
                    pass
                continue
            if not line.strip():
                continue
            self.append(line)
            self.react(line)
        self.refresh()

    def react(self, line):
        text = line.split(" ", 1)[1] if line[:2].isdigit() and " " in line else line
        if "body solver stopped after" in text or "helper is gone" in text:
            self.notify("Body solver restarting", "Standable's solver stopped; it's being restarted.")
        elif text.startswith("WARNING") or "is in use" in text or "couldn't find Proton" in text \
                or "needs to be started once" in text:
            self.notify(APP_NAME, text)
        if not line[:2].isdigit():
            self.last_err = text  # plain lines are errors (sys.exit messages, tracebacks)

    def on_finished(self, code, _status):
        ran = time.time() - self.started_at
        self.proc.deleteLater()
        self.proc = None
        self.status = {}
        expected = self.stopping
        self.stopping = False
        self.append(f"--- the bridge stopped (exit code {code}) ---")
        if expected:
            then, self.after_stop = self.after_stop, None
            if then:
                then()
        elif self.settings["auto_restart"] and ran > 30:
            self.notify(APP_NAME, "The bridge stopped unexpectedly; restarting it.")
            QTimer.singleShot(3000, self.start)
        else:
            msg = self.last_err or f"The bridge stopped (exit code {code}). See the Log tab."
            self.notify(APP_NAME + " stopped", msg)
            self.show_window()
        self.refresh()

    # -- actions -------------------------------------------------------------------------------
    def toggle(self):
        if self.proc:
            self.stop()
        else:
            self.start()

    def restart_bridge(self):
        if self.proc:
            self.append("--- restarting ---")
            self.stop(then=lambda: QTimer.singleShot(1000, self.start))
        else:
            self.start()

    def restart_solver(self):
        if self.proc and self.proc.processId():
            os.kill(self.proc.processId(), signal.SIGUSR1)
        else:
            self.start()

    def open_standable(self):
        if not self.proc:
            self.start()
            return
        if self.status.get("standable"):
            self.notify(APP_NAME, "Standable's window is already open (check your taskbar).")
            return
        QProcess.startDetached(sys.executable, [str(BRIDGE), "--window"], str(HERE))

    def take_over(self):
        pid = other_bridge()
        if pid:
            self.append(f"stopping the other bridge (pid {pid})...")
            try:
                os.kill(pid, signal.SIGTERM)
            except OSError:
                pass
            self.wait_other(pid, time.time())
        else:
            self.start()

    def wait_other(self, pid, since):
        try:
            os.kill(pid, 0)
            alive = True
        except OSError:
            alive = False
        if alive and time.time() - since < 20:
            QTimer.singleShot(500, lambda: self.wait_other(pid, since))
            return
        if alive:
            os.kill(pid, signal.SIGKILL)
        PIDFILE.unlink(missing_ok=True)
        QTimer.singleShot(1500, self.start)

    def ensure_tracker_server(self):
        """The tracker server runs on its own (survives bridge restarts and even this app
        restarting): WiVRn connects to it once per headset connection."""
        if pid_alive(TRACKER_PID):
            return
        LOGDIR.mkdir(parents=True, exist_ok=True)
        with open(LOGDIR / "trackers.log", "a") as logf:
            subprocess.Popen([sys.executable, str(TRACKER_SERVER)], stdout=logf, stderr=subprocess.STDOUT,
                             stdin=subprocess.DEVNULL, cwd=str(HERE), start_new_session=True)
        self.append("started the tracker link for WiVRn")
        self.server_started = time.time()

    def stop_tracker_server(self):
        pid = pid_alive(TRACKER_PID)
        if pid:
            os.kill(pid, signal.SIGTERM)
            self.append("stopped the tracker link for WiVRn")

    def set_output(self, mode):
        if mode == self.settings["output"]:
            return
        self.set_setting("output", mode)
        self.append(f"--- trackers now go to VRChat as {'SteamVR-style trackers' if mode == 'trackers' else 'OSC'} ---")
        if mode == "trackers":
            self.ensure_tracker_server()
            QMessageBox.information(
                self.win, APP_NAME,
                "SteamVR-style trackers are on.\n\nWiVRn only picks them up when it starts a new session "
                "(just reconnecting the headset isn't enough), so once now: press Restart WiVRn (in the "
                "window or tray menu), press Connect in the headset, then start VRChat.\n\nAfter that, Standable and its solver can be restarted any time without "
                "touching WiVRn or VRChat. Keep Legwork Standable running (in the tray) while you play."
                "\n\nIn VRChat you can turn OSC trackers off; calibrate FBT as usual.")
        else:
            self.stop_tracker_server()
        if self.proc:
            self.restart_bridge()

    def confirm(self, text):
        box = QMessageBox(QMessageBox.Question, APP_NAME, text, QMessageBox.Yes | QMessageBox.Cancel, self.win)
        box.setDefaultButton(QMessageBox.Yes)
        return box.exec() == QMessageBox.Yes

    def wivrn_action(self, what, question):
        if self.wivrn_busy:
            self.notify(APP_NAME, "Already working on WiVRn; give it a moment.")
            return
        if not self.confirm(question):
            return
        if self.settings["output"] == "trackers":
            self.ensure_tracker_server()  # must be up before the headset connects
        self.wivrn_busy = True

        def work():
            try:
                what(self.relay.message.emit)
            except (OSError, subprocess.SubprocessError) as e:
                self.relay.message.emit(f"WiVRn: {e}")
            finally:
                self.wivrn_busy = False
        threading.Thread(target=work, daemon=True).start()

    def restart_wivrn(self):
        self.wivrn_action(WiVRn.restart, "Restart WiVRn?\n\nThis closes VRChat and anything else running "
                          "in VR. When it's back, press Connect in the headset.")

    def wivrn_message(self, text):
        self.append(text)
        self.notify("WiVRn", text)

    def open_logs(self):
        LOGDIR.mkdir(parents=True, exist_ok=True)
        QProcess.startDetached("xdg-open", [str(LOGDIR)])

    def set_setting(self, key, value):
        self.settings[key] = value
        save_settings(self.settings)

    def set_autostart(self, on):
        if on:
            AUTOSTART.parent.mkdir(parents=True, exist_ok=True)
            AUTOSTART.write_text(
                "[Desktop Entry]\nType=Application\nName=" + APP_NAME + "\n"
                f'Exec="{LAUNCHER}" --hidden\nIcon=legwork-standable\nTerminal=false\n'
                "X-GNOME-Autostart-enabled=true\n")
        else:
            AUTOSTART.unlink(missing_ok=True)

    def show_window(self):
        if not self.win.isVisible():
            self.win.place()
        self.win.show()
        self.win.raise_()
        self.win.activateWindow()

    def hidden_to_tray(self):
        if not self.settings["told_tray"]:
            self.set_setting("told_tray", True)
            self.tray.showMessage(APP_NAME, "Still running in the tray. Right-click its icon to quit.",
                                  self.icon, 5000)

    def on_tray(self, reason):
        if reason in (QSystemTrayIcon.Trigger, QSystemTrayIcon.DoubleClick):
            if self.win.isVisible() and self.win.isActiveWindow():
                self.win.hide()
            else:
                self.show_window()

    def on_second_instance(self):
        conn = self.server.nextPendingConnection()
        if conn:
            conn.disconnectFromServer()
        self.show_window()

    def notify(self, title, msg):
        if self.settings["notify"]:
            self.tray.showMessage(title, msg, self.icon, 6000)

    def quit(self):
        if self.quitting:
            return
        self.quitting = True
        self.win.hide()
        self.tray.setToolTip(APP_NAME + ": stopping...")
        self.stop(then=lambda: (self.stop_tracker_server(), self.qapp.quit()))

    def append(self, line):
        self.win.log.appendPlainText(line)
        self.win.log.moveCursor(QTextCursor.End)

    # -- display -------------------------------------------------------------------------------
    def refresh(self):
        w = self.win
        running = self.proc is not None
        fresh = running and time.monotonic() - self.status_time < 3
        s = self.status if fresh else {}
        rows = w.rows

        def row(key, color, text):
            d, v, _ = rows[key]
            d.set(color)
            v.setText(text)

        trackers_mode = self.settings["output"] == "trackers"
        for part in rows["link"]:
            part.setVisible(trackers_mode)
        link = tracker_status() if trackers_mode else None
        link_ok = bool(link and link.get("wivrn"))
        w.link_box.setVisible(trackers_mode and link is not None and not link_ok
                              and time.time() - getattr(self, "server_started", 0) > 3)
        if trackers_mode:
            if link is None:
                row("link", RED, "not running")
                if running and not self.stopping:
                    self.ensure_tracker_server()
            else:
                row("link", GREEN if link_ok else AMBER, "connected" if link_ok else "restart WiVRn")

        if not running:
            for k in rows:
                if k != "link":
                    row(k, GREY, "-")
        else:
            row("wivrn", GREEN if s.get("wivrn") else AMBER, "connected" if s.get("wivrn") else "waiting")
            row("solver", GREEN if s.get("solver") else AMBER, "running" if s.get("solver") else "starting")
            if self.settings["open_standable"] or s.get("standable"):
                row("standable", GREEN if s.get("standable") else AMBER, "open" if s.get("standable") else "closed")
            else:
                row("standable", GREY, "off")
            n, rate = len(s.get("trackers", [])), s.get("rate", 0)
            how = "WiVRn" if trackers_mode else "OSC"
            row("vrchat", GREEN if n and (link_ok or not trackers_mode) else AMBER,
                f"{n} via {how}, {rate}/s" if n else "none")

        if self.stopping:
            summary, color = "Stopping...", AMBER
        elif not running:
            if w.conflict.isVisible():
                summary, color = "Another copy is already running.", AMBER
            else:
                summary, color = "Stopped.", RED
        elif not fresh:
            summary, color = "Starting...", AMBER
        elif not s.get("wivrn"):
            summary, color = "Waiting for your headset: start WiVRn and connect.", AMBER
        elif not s.get("solver"):
            summary, color = "Starting Standable's body solver...", AMBER
        elif not s.get("trackers"):
            summary, color = "Waiting for Standable's trackers (turn Standable on in its window).", AMBER
        elif trackers_mode and not link_ok:
            summary, color = "Trackers ready; press Restart WiVRn so WiVRn picks them up.", AMBER
        else:
            how = "SteamVR-style trackers" if trackers_mode else "OSC trackers"
            summary, color = f"Sending {len(s['trackers'])} {how} to VRChat.", GREEN
        w.summary.setText(summary)
        w.b_toggle.setText("Stop" if running else "Start")
        self.m_toggle.setText("Stop" if running else "Start")
        w.b_window.setEnabled(running)
        self.m_title.setText(f"{APP_NAME}: {summary}")
        self.tray.setToolTip(f"{APP_NAME}\n{summary}")
        if color != self.overall:
            self.overall = color
            self.tray.setIcon(badge(self.icon, color))


def main():
    # a second launch just shows the running one's window
    sock = QLocalSocket()
    sock.connectToServer(SOCKET_NAME)
    if sock.waitForConnected(500):
        sock.disconnectFromServer()
        return 0
    qapp = QApplication(sys.argv)
    qapp.setApplicationName(APP_NAME)
    qapp.setDesktopFileName("legwork-standable")
    qapp.setQuitOnLastWindowClosed(False)
    if not QSystemTrayIcon.isSystemTrayAvailable():
        QMessageBox.warning(None, APP_NAME, "No system tray found; closing the window will hide it. "
                                            "Start the app again to bring the window back.")
    app = TrayApp(qapp)  # noqa: F841  (keeps it alive)
    signal.signal(signal.SIGINT, lambda *a: app.quit())
    signal.signal(signal.SIGTERM, lambda *a: app.quit())
    keepalive = QTimer()  # lets Python handle signals while Qt runs
    keepalive.timeout.connect(lambda: None)
    keepalive.start(300)
    return qapp.exec()


if __name__ == "__main__":
    sys.exit(main())
