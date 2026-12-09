#!/bin/bash
# Removes Legwork Standable. Your settings (~/.config/legwork) and logs (~/.local/state/legwork)
# are kept; delete them by hand if you want them gone too.
DATA="${XDG_DATA_HOME:-$HOME/.local/share}"
if pgrep -f "legwork-standable/bridge/standable_bridge.py" >/dev/null; then
	echo "Legwork Standable is running; close its window first."
	exit 1
fi
if pgrep -f "legwork-standable/bridge/legwork_tray.py" >/dev/null; then
	echo "Legwork Standable is running; quit it (right-click its tray icon > Quit) first."
	exit 1
fi
rm -rf "$DATA/legwork-standable"
rm -f "${XDG_CONFIG_HOME:-$HOME/.config}/autostart/legwork-standable.desktop"
rm -f "$HOME/.local/bin/legwork-standable" "$DATA/applications/legwork-standable.desktop" \
	"$DATA/icons/hicolor/scalable/apps/legwork-standable.svg"
rm -f /dev/shm/legwork-standable-vr
command -v update-desktop-database >/dev/null && update-desktop-database "$DATA/applications" >/dev/null 2>&1 || true
echo "Legwork Standable removed."
