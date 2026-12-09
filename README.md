# Legwork Standable

Use **Standable: Full Body Estimation** with a **WiVRn** headset (e.g. Quest 3) for
full-body tracking in **VRChat**, without SteamVR.

Standable's body estimation runs as usual, but instead of SteamVR, a small host program feeds
it your headset and controller positions from WiVRn and sends its 8 trackers (hips, chest,
elbows, knees, feet) to VRChat as OSC trackers. VRChat keeps running on WiVRn (via xrizer or
OpenComposite); SteamVR never starts.

> **This is a 100% AI-made project.** All of the code, scripts and documentation were written by
> Claude (Anthropic's AI) in Claude Code. The repository owner directed it and tested it, and
> claims no credit for the work.

> Not affiliated with or endorsed by the developers of Standable. You need your own copy of
> Standable from Steam. This package contains none of Standable's files; it runs the copy
> you have installed.

## Requirements

- Linux, x86-64
- [WiVRn](https://github.com/WiVRn/WiVRn) (Flatpak or distro package), with VRChat already
  working through it
- Steam, with **Standable: Full Body Estimation** installed and started from Steam once
  (so Steam sets up its Proton prefix), and a Proton version (Proton Experimental works)
- Python 3 with PySide6 (Qt), and to build: a C/C++ compiler, make, pkg-config and the OpenXR development files

## Install

1. Install the build tools if you don't have them:

   | Distro | Command |
   |---|---|
   | Arch / Manjaro / CachyOS | `sudo pacman -S --needed base-devel openxr python pyside6` |
   | Debian / Ubuntu / Mint | `sudo apt install build-essential pkg-config libopenxr-dev python3 python3-pyside6.qtwidgets python3-pyside6.qtnetwork` |
   | Fedora | `sudo dnf install gcc gcc-c++ make pkgconf openxr-devel python3 python3-pyside6` |
   | openSUSE | `sudo zypper install gcc gcc-c++ make pkgconf openxr-devel python3 python3-PySide6` |

   If your distro has no PySide6 package: `pip install --user PySide6`.

2. Get Legwork Standable, either:
   - download `legwork-standable-<version>.tar.gz` from the **Releases** page (right side of the
     GitHub page) and unpack it:
     ```
     tar xf legwork-standable-*.tar.gz
     cd legwork-standable-*/
     ```
   - or clone the repository:
     ```
     git clone https://github.com/Ich-sama/legwork-standable.git
     cd legwork-standable
     ```

3. Build and install:
   ```
   ./install.sh
   ```

`install.sh` tells you which packages to install if anything is missing.
To update later, get the new version and run `./install.sh` again. Everything goes into
your home folder: `~/.local/share/legwork-standable`, a menu entry and `~/.local/bin/legwork-standable`.

To remove it: `~/.local/share/legwork-standable/uninstall.sh`

## Use

1. Start WiVRn and connect your headset.
2. Start **Legwork Standable** from your application menu. A small window opens in the
   bottom-right corner showing the headset, body solver, Standable window and trackers.
   Close it and Legwork Standable keeps running in the system tray; click the tray icon to
   bring the window back, right-click it for Restart, Open Standable and **Quit**.
3. Standable's window opens on your desktop; set it up and switch it on there as usual. The
   body tracking also works with that window closed; **Open Standable** brings it back.
4. In VRChat: enable OSC (Action menu > Options > OSC > Enabled), then **Calibrate FBT**.

Moving your playspace (e.g. with WayVR) is handled: the trackers stay with you.

### OSC trackers or SteamVR-style trackers

In **Settings**, choose how the trackers reach VRChat:

- **OSC trackers** (default): VRChat's OSC trackers. Enable OSC in VRChat.
- **SteamVR-style trackers (through WiVRn)**: real tracker devices, like Vive trackers. They
  appear in any SteamVR game running on xrizer/OpenComposite, not only VRChat. Legwork Standable
  plays the part of a SlimeVR server, which WiVRn has built-in support for; nothing else to install.
  - WiVRn only looks for the trackers when it starts a new session, so after switching to this
    mode (or after quitting and restarting Legwork Standable): press **Restart WiVRn** (in the
    window or the tray menu), press Connect in the headset, then start VRChat. Just reconnecting
    the headset isn't enough: WiVRn keeps its session while apps are connected. The status
    window says when a restart is needed. Restarting WiVRn closes VRChat.
  - Standable, its body solver and **Restart everything** can be restarted at any time without
    reconnecting anything: the link to WiVRn runs separately and stays up. While the solver
    restarts, the trackers follow your head instead of freezing.
  - Turn VRChat's OSC trackers off if you used them before, so it doesn't get both.
  - Not for use together with the real SlimeVR server (they use the same connection).

### Settings

The **Settings** tab of the window has:

- **Start when I log in** (it starts hidden in the tray)
- **Start hidden in the tray**
- **Open Standable's window when starting**
- **Restart the bridge if it stops unexpectedly**
- **Show notifications**
- **Restart body solver** (fixes a frozen body without closing anything else),
  **Restart everything**, **Open log folder**

Body settings (height, calibration, and so on) stay in Standable's own window.

No tray (or prefer a terminal)? `legwork-standable --cli` runs it in the terminal as before;
Ctrl+C stops it.

## Good to know

- Standable's body solver can crash after about an hour. Legwork Standable notices and restarts
  it within a few seconds; you may see the body pause briefly.
- Don't run SteamVR at the same time.
- If VRChat shows two sets of trackers, another OSC tracking app is running too.
- **Auto-calibration in VRChat** (Standable presses VRChat's calibrate for you): press
  **Set Recommended VRChat Settings** in Standable once. Standable and VRChat run in separate
  Proton prefixes, so that button saves the settings where VRChat can't see them; Legwork
  Standable copies them into VRChat's prefix the next time VRChat isn't running (a backup is kept
  as `user.reg.before-legwork` there), and links VRChat's log folder so Standable can follow the
  calibration. Then restart VRChat. With these settings, one trigger calibrates in VRChat.

## Troubleshooting

Logs are in `~/.local/state/legwork/`:

- `host.log`: the host and Standable's driver (the body solver)
- `standable.log`: Standable's window (Proton)
- `fake-vrclient.log`: what Standable's window asked of the stand-in for SteamVR

The **Log** tab shows what the bridge is doing. Common messages:

- *waiting for WiVRn...*: start WiVRn and connect the headset.
- *UDP port 47290 is in use*: SteamVR (or a second copy) is running; close it.
- *needs to be started once from Steam first*: start Standable from Steam once, close it, retry.

## How it works

```
WiVRn ──(OpenXR, legwork-xr)──> standable-host ── loads Standable's own SteamVR driver and
                                                   gives it what SteamVR would: a headset,
                                                   two controllers, settings, properties
         Standable's driver + its helper estimate the body ──> 8 trackers
standable-host ──> OSC 127.0.0.1:9000 ──> VRChat

Standable's window (Proton) ──> fakevr/vrclient.so: answers its OpenVR calls from the host
```

The host implements the public OpenVR driver interfaces (`openvr_driver.h`) and the stand-in
client implements the public client interfaces (`openvr.h`), at the interface versions Standable
uses (OpenVR 2.12.14). Building from source: `make` (see the Makefile).

## License

Public domain ([The Unlicense](LICENSE)): do whatever you want with it: use, change, share,
sell, no credit needed.

The one exception is `app/bridge/host/include/openvr*.h`: those are Valve's OpenVR headers,
under the BSD 3-clause license in `licenses/OpenVR-LICENSE.txt` (keep that notice with them).

## Contributors

- **Claude** (Anthropic), via Claude Code: wrote all of it
- **Ich-sama**: idea, direction and testing
