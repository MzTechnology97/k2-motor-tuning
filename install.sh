#!/bin/bash
# Link the k2_motor_tuning plugin into Kalico and add its Moonraker update
# manager entry. Restarts nothing.
#
#   ./install.sh                  install
#   ./install.sh --uninstall      remove the link and the entry
#   ./install.sh --no-moonraker   leave moonraker.conf alone
#
# KLIPPER_PATH (default ~/klipper) and MOONRAKER_CONF (default
# ~/printer_data/config/moonraker.conf) override the paths.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
set -eu

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG=k2_motor_tuning
KLIPPER_PATH="${KLIPPER_PATH:-$HOME/klipper}"
MOONRAKER_CONF="${MOONRAKER_CONF:-$HOME/printer_data/config/moonraker.conf}"
BEGIN="# >>> k2_motor_tuning update manager (install.sh) >>>"
END="# <<< k2_motor_tuning update manager <<<"

uninstall=0
moonraker=1
for arg in "$@"; do
    case "$arg" in
        --uninstall) uninstall=1 ;;
        --no-moonraker) moonraker=0 ;;
        -h|--help) sed -n 2,10p "$0"; exit 0 ;;
        *) echo "unknown option: $arg" >&2; exit 2 ;;
    esac
done

if [ "$(id -u)" -eq 0 ]; then
    echo "Run this as the user Kalico runs as, not as root." >&2
    exit 1
fi
PLUGINS="$KLIPPER_PATH/klippy/plugins"
if [ ! -d "$PLUGINS" ]; then
    echo "$PLUGINS not found: this needs Kalico (set KLIPPER_PATH)." >&2
    exit 1
fi
LINK="$PLUGINS/$PKG"

is_ours() { [ -L "$1" ] && [ "$(readlink "$1")" = "$REPO/$PKG" ]; }
backup() {
    local copy
    copy="$1.k2mt-$(date +%Y%m%d-%H%M%S).bak"
    cp -p "$1" "$copy"
    echo "saved a copy of $1 as $copy"
}
has_entry() { [ -f "$MOONRAKER_CONF" ] && grep -qF "$BEGIN" "$MOONRAKER_CONF"; }

if [ "$uninstall" -eq 1 ]; then
    if is_ours "$LINK"; then
        rm "$LINK"
        echo "removed $LINK"
    elif [ -e "$LINK" ] || [ -L "$LINK" ]; then
        echo "$LINK is not this checkout's link; left alone" >&2
    fi
    if [ "$moonraker" -eq 1 ] && has_entry; then
        backup "$MOONRAKER_CONF"
        tmp="$(mktemp)"
        awk -v b="$BEGIN" -v e="$END" \
            '$0 == b {skip = 1} !skip {print} $0 == e {skip = 0}' \
            "$MOONRAKER_CONF" > "$tmp"
        cat "$tmp" > "$MOONRAKER_CONF"     # keeps owner and permissions
        rm -f "$tmp"
        echo "removed the update manager entry from $MOONRAKER_CONF"
    fi
    echo "Remove [k2_motor_tuning] from the printer configuration, then"
    echo "restart Klipper and Moonraker while the printer is idle."
    exit 0
fi

# nothing of another plugin or of Kalico itself is ever replaced
for path in "$LINK" "$KLIPPER_PATH/klippy/extras/$PKG" \
            "$KLIPPER_PATH/klippy/extras/$PKG.py"; do
    if [ "$path" = "$LINK" ] && is_ours "$path"; then
        continue
    fi
    if [ -e "$path" ] || [ -L "$path" ]; then
        echo "$path exists and is not this checkout's link; nothing changed." >&2
        exit 1
    fi
done
ln -sfn "$REPO/$PKG" "$LINK"
echo "linked $LINK -> $REPO/$PKG"

if [ "$moonraker" -eq 1 ]; then
    if [ ! -f "$MOONRAKER_CONF" ]; then
        echo "$MOONRAKER_CONF not found: no update manager entry added."
    elif grep -q '^\[update_manager k2_motor_tuning\]' "$MOONRAKER_CONF"; then
        echo "$MOONRAKER_CONF already has [update_manager k2_motor_tuning]."
    else
        origin="$(git -C "$REPO" remote get-url origin 2>/dev/null \
            || echo https://github.com/MzTechnology97/k2-motor-tuning.git)"
        backup "$MOONRAKER_CONF"
        printf '\n%s\n[update_manager k2_motor_tuning]\ntype: git_repo\npath: %s\norigin: %s\nprimary_branch: main\nmanaged_services: klipper\ninfo_tags:\n  desc=K2 motor tuning (Kalico plugin)\n%s\n' \
            "$BEGIN" "$REPO" "$origin" "$END" >> "$MOONRAKER_CONF"
        echo "added [update_manager k2_motor_tuning] to $MOONRAKER_CONF"
    fi
fi

cat <<EOF

Next, while nothing is printing:
  1. add a [k2_motor_tuning] section to the printer configuration;
  2. restart Moonraker (for the update manager entry) and Klipper.
EOF
