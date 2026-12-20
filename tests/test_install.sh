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

# web/install-panel.sh against a copy of a Mainsail nginx site
SITE="$T/mainsail"
printf 'server {\n    root /x;\n    location / {\n        try_files $uri /index.html;\n    }\n}\n' > "$SITE"
cp "$SITE" "$T/site.orig"
printf '[{"title": "Other", "href": "/other/"}]' > "$T/navi.json"
export NGINX_SITE="$SITE" SNIPPET="$T/snippet.conf" NAVI="$T/navi.json" \
    SUDO="" NGINX_CHECK=true NGINX_RELOAD=true
"$REPO/web/install-panel.sh" > /dev/null
"$REPO/web/install-panel.sh" > /dev/null                # twice is harmless
[ "$(grep -c "include $T/snippet.conf;" "$SITE")" = 1 ] || fail "include"
[ "$(grep -n 'include' "$SITE" | cut -d: -f1)" -lt \
  "$(grep -n 'location / {' "$SITE" | cut -d: -f1)" ] || fail "include order"
grep -qF "alias $REPO/web/;" "$T/snippet.conf" || fail "snippet"
python3 -c 'import json,sys; i=json.load(open(sys.argv[1])); assert [x["href"] for x in i] == ["/other/", "/server/k2-motor-tuning/"], i' \
    "$T/navi.json" || fail "navi"
ls "$SITE".k2mt-*.bak > /dev/null || fail "site backup"
"$REPO/web/install-panel.sh" -u > /dev/null
cmp -s "$SITE" "$T/site.orig" || fail "site not restored"
[ ! -e "$T/snippet.conf" ] || fail "snippet left"
python3 -c 'import json,sys; assert len(json.load(open(sys.argv[1]))) == 1' \
    "$T/navi.json" || fail "navi entry left"
# nginx refusing the change puts the site back
if NGINX_CHECK=false "$REPO/web/install-panel.sh" > /dev/null 2>&1; then
    fail "installed although nginx refused"
fi
cmp -s "$SITE" "$T/site.orig" || fail "site not restored after a refusal"
echo "web/install-panel.sh: ok"
