#!/bin/bash
# install.sh against a fake Kalico tree and moonraker.conf.
set -eu
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
T="$(mktemp -d)"
trap 'rm -rf "$T"' EXIT
mkdir -p "$T/klipper/klippy/plugins" "$T/klipper/klippy/extras"
printf '[server]\nhost: 0.0.0.0\n' > "$T/moonraker.conf"
export KLIPPER_PATH="$T/klipper" MOONRAKER_CONF="$T/moonraker.conf"
fail() { echo "FAIL: $*" >&2; exit 1; }

"$REPO/install.sh" > /dev/null
[ "$(readlink "$T/klipper/klippy/plugins/k2_motor_tuning")" = \
  "$REPO/k2_motor_tuning" ] || fail "link"
[ "$(grep -c '^\[update_manager k2_motor_tuning\]' "$T/moonraker.conf")" = 1 ] \
  || fail "entry"
ls "$T"/moonraker.conf.k2mt-*.bak > /dev/null || fail "backup"

"$REPO/install.sh" > /dev/null                      # twice is harmless
[ "$(grep -c '^\[update_manager k2_motor_tuning\]' "$T/moonraker.conf")" = 1 ] \
  || fail "entry added twice"

"$REPO/install.sh" --uninstall > /dev/null
[ ! -e "$T/klipper/klippy/plugins/k2_motor_tuning" ] || fail "link left"
[ "$(cat "$T/moonraker.conf")" = "$(printf '[server]\nhost: 0.0.0.0\n')" ] \
  || fail "moonraker.conf not restored"

# a foreign file with the same name is never replaced
mkdir "$T/klipper/klippy/plugins/k2_motor_tuning"
if "$REPO/install.sh" > /dev/null 2>&1; then fail "replaced a directory"; fi
[ -d "$T/klipper/klippy/plugins/k2_motor_tuning" ] || fail "directory gone"
rmdir "$T/klipper/klippy/plugins/k2_motor_tuning"

# Klipper without a plugins directory is refused
rmdir "$T/klipper/klippy/plugins"
if "$REPO/install.sh" > /dev/null 2>&1; then fail "installed without plugins/"; fi
echo "install.sh: ok"
