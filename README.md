# Legwork Standable

Use **Standable: Full Body Estimation** with a **WiVRn** headset (e.g. Quest 3) for
full-body tracking in **VRChat**, without SteamVR.

Standable's body estimation runs as usual, but instead of SteamVR, a small host program feeds
it your headset and controller positions from WiVRn and sends its 8 trackers (hips, chest,
elbows, knees, feet) to VRChat as OSC trackers. VRChat keeps running on WiVRn (via xrizer or
OpenComposite); SteamVR never starts.

> Not affiliated with or endorsed by the developers of Standable. You need your own copy of
> Standable from Steam. This package contains none of Standable's files; it runs the copy
> you have installed.

## Requirements

- Linux, x86-64
- [WiVRn](https://github.com/WiVRn/WiVRn) (Flatpak or distro package), with VRChat already
  working through it
- Steam, with **Standable: Full Body Estimation** installed and started from Steam once
  (so Steam sets up its Proton prefix), and a Proton version (Proton Experimental works)
- Python 3, and to build: a C/C++ compiler, make, pkg-config and the OpenXR development files

## Install

1. Install the build tools if you don't have them:

   | Distro | Command |
   |---|---|
   | Arch / Manjaro / CachyOS | `sudo pacman -S --needed base-devel openxr python` |
   | Debian / Ubuntu / Mint | `sudo apt install build-essential pkg-config libopenxr-dev python3` |
   | Fedora | `sudo dnf install gcc gcc-c++ make pkgconf openxr-devel python3` |
   | openSUSE | `sudo zypper install gcc gcc-c++ make pkgconf openxr-devel python3` |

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
2. Start **Legwork Standable** from your application menu. A terminal window shows its status;
   close it to stop everything.
3. Standable's window opens on your desktop; set it up and switch it on there as usual. The
   body tracking also works with that window closed; starting Legwork Standable again while it
   runs reopens the window.
4. In VRChat: enable OSC (Action menu > Options > OSC > Enabled), then **Calibrate FBT**.

Moving your playspace (e.g. with WayVR) is handled: the trackers stay with you.

## Good to know

- Standable's body solver can crash after about an hour. Legwork Standable notices and restarts
  it within a few seconds; you may see the body pause briefly.
- Don't run SteamVR at the same time.
- If VRChat shows two sets of trackers, another OSC tracking app is running too.

## Troubleshooting

Logs are in `~/.local/state/legwork/`:

- `host.log`: the host and Standable's driver (the body solver)
- `standable.log`: Standable's window (Proton)
- `fake-vrclient.log`: what Standable's window asked of the stand-in for SteamVR

Common messages in the terminal window:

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
