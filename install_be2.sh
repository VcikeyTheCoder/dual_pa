#!/bin/bash
# Install dual_pa into Kalico bleeding-edge-v2
#
#   bash install_be2.sh              install (or update) and restart Klipper
#   bash install_be2.sh --uninstall  remove it
#
# Optional environment: KLIPPER_DIR (default ~/kalico, or ~/klipper if that
# is where Kalico is installed), KLIPPER_SERVICE (default klipper)
set -e

SRCDIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVICE="${KLIPPER_SERVICE:-klipper}"

if [ -z "$KLIPPER_DIR" ]; then
    KLIPPER_DIR="$HOME/kalico"
    [ ! -d "$KLIPPER_DIR/klippy" ] && KLIPPER_DIR="$HOME/klipper"
fi
DEST="$KLIPPER_DIR/klippy/plugins"
REL="klippy/plugins/dual_pa.py"
EXCLUDE="$KLIPPER_DIR/.git/info/exclude"

restart() {
    if systemctl list-units --full --all 2>/dev/null \
            | grep -q "^ *$SERVICE.service"; then
        echo "Restarting $SERVICE"
        sudo systemctl restart "$SERVICE"
    else
        echo "Restart Klipper to load the change"
    fi
}

if [ "$1" = "--uninstall" ]; then
    rm -f "$DEST/dual_pa.py"
    [ -f "$EXCLUDE" ] && sed -i "\|^$REL\$|d" "$EXCLUDE"
    echo "dual_pa removed. Delete the [dual_pa] section from printer.cfg."
    restart
    exit 0
fi

if [ ! -d "$DEST" ] || ! grep -q "class PALinearModel" \
        "$KLIPPER_DIR/klippy/kinematics/extruder.py" 2>/dev/null; then
    echo "Kalico bleeding-edge-v2 not found in $KLIPPER_DIR (set KLIPPER_DIR)." >&2
    echo "For Klipper or Kalico main use install.sh" >&2
    exit 1
fi

# No C part: bleeding-edge-v2's own extruder kinematics are used
ln -sf "$SRCDIR/bleeding_edge_v2/dual_pa.py" "$DEST/dual_pa.py"
if [ -f "$EXCLUDE" ] && ! grep -qx "$REL" "$EXCLUDE"; then
    echo "$REL" >> "$EXCLUDE"
fi
echo "Linked $DEST/dual_pa.py (bleeding-edge-v2)"
restart
