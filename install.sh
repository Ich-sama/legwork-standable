#!/bin/bash
# Installs Legwork Standable for the current user (no root needed, nothing outside your home).
#   ./install.sh            build and install
#   ./install.sh --no-build install prebuilt binaries as they are
set -e
cd "$(dirname "$(readlink -f "$0")")"

DATA="${XDG_DATA_HOME:-$HOME/.local/share}"
DEST="$DATA/legwork-standable"
BIN="$HOME/.local/bin"
APPS="$DATA/applications"
ICONS="$DATA/icons/hicolor/scalable/apps"

missing=()
command -v python3 >/dev/null || missing+=("python3")
python3 -c "import PySide6.QtWidgets, PySide6.QtNetwork" 2>/dev/null || missing+=("PySide6 (Qt for Python)")
if [ "$1" != "--no-build" ]; then
	command -v make >/dev/null || missing+=("make")
	command -v g++ >/dev/null || missing+=("g++")
	command -v cc >/dev/null || missing+=("a C compiler")
	if ! pkg-config --exists openxr 2>/dev/null && [ ! -f /usr/include/openxr/openxr.h ]; then
		missing+=("OpenXR development files")
	fi
fi
if [ ${#missing[@]} -gt 0 ]; then
	echo "Missing: ${missing[*]}"
	echo
	echo "Install them with your package manager, for example:"
	echo "  Arch / Manjaro / CachyOS:  sudo pacman -S --needed base-devel openxr python pyside6"
	echo "  Debian / Ubuntu / Mint:    sudo apt install build-essential pkg-config libopenxr-dev python3 python3-pyside6.qtwidgets python3-pyside6.qtnetwork"
	echo "  Fedora:                    sudo dnf install gcc gcc-c++ make pkgconf openxr-devel python3 python3-pyside6"
	echo "  openSUSE:                  sudo zypper install gcc gcc-c++ make pkgconf openxr-devel python3 python3-PySide6"
	echo "  (or, on any distro:          pip install --user PySide6)"
	exit 1
fi

if [ "$1" != "--no-build" ]; then
	echo "Building..."
	make
fi
for f in app/xr/legwork-xr app/bridge/host/standable-host app/bridge/fakevr/bin/linux64/vrclient.so; do
	[ -x "$f" ] || [ -f "$f" ] || { echo "$f wasn't built"; exit 1; }
done

if pgrep -f "legwork-standable/bridge/standable_bridge.py" >/dev/null; then
	echo "Legwork Standable is running; close its window first, then run this again."
	exit 1
fi

if pgrep -f "legwork-standable/bridge/legwork_tray.py" >/dev/null; then
	echo "Legwork Standable is running; quit it (right-click its tray icon > Quit), then run this again."
	exit 1
fi

echo "Installing to $DEST"
rm -rf "$DEST"
mkdir -p "$DEST" "$BIN" "$APPS" "$ICONS"
cp -r app/. "$DEST/"
cp -r licenses README.md LICENSE "$DEST/"
cp uninstall.sh "$DEST/"
chmod +x "$DEST/bridge/legwork-standable" "$DEST/uninstall.sh"
ln -sf "$DEST/bridge/legwork-standable" "$BIN/legwork-standable"
cp icon/legwork-standable.svg "$ICONS/legwork-standable.svg"

cat > "$APPS/legwork-standable.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=Legwork Standable
GenericName=Full-body tracking for VRChat
Comment=Standable on WiVRn without SteamVR: sends its trackers to VRChat over OSC
Exec="$DEST/bridge/legwork-standable"
Icon=legwork-standable
Terminal=false
Categories=Game;
Keywords=VR;VRChat;Standable;WiVRn;FBT;OSC;
EOF
command -v update-desktop-database >/dev/null && update-desktop-database "$APPS" >/dev/null 2>&1 || true
command -v gtk-update-icon-cache >/dev/null && gtk-update-icon-cache -q "$DATA/icons/hicolor" 2>/dev/null || true

echo
echo "Done. Start \"Legwork Standable\" from your application menu (or run: legwork-standable)."
case ":$PATH:" in *":$BIN:"*) ;; *) echo "(Note: $BIN isn't in your PATH; the menu entry works regardless.)" ;; esac
