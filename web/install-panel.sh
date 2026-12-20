#!/bin/bash
# Serve the motor tuning page at http://<printer>/server/k2-motor-tuning/
# and add it to Mainsail's sidebar. Needs sudo for nginx.
#
#   web/install-panel.sh        install
#   web/install-panel.sh -u     remove
#
# The page lives under /server/ because Mainsail's service worker answers
# every other unknown path with Mainsail itself; nginx takes this location
# before the Moonraker one. NGINX_SITE (default
# /etc/nginx/sites-available/mainsail) and NAVI (default
# ~/printer_data/config/.theme/navi.json) override the paths; SUDO,
# NGINX_CHECK and NGINX_RELOAD exist for the tests.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
set -eu

WEB="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NGINX_SITE="${NGINX_SITE:-/etc/nginx/sites-available/mainsail}"
SNIPPET="${SNIPPET:-/etc/nginx/snippets/k2-motor-tuning.conf}"
NAVI="${NAVI:-$HOME/printer_data/config/.theme/navi.json}"
SUDO="${SUDO-sudo}"
NGINX_CHECK="${NGINX_CHECK:-nginx -t -q}"
NGINX_RELOAD="${NGINX_RELOAD:-systemctl reload nginx}"
BEGIN="# BEGIN k2-motor-tuning"
END="# END k2-motor-tuning"
HREF=/server/k2-motor-tuning/

remove=0
case "${1:-}" in
    -u|--uninstall) remove=1 ;;
    "") ;;
    -h|--help) sed -n 2,14p "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
esac
if [ "$(id -u)" -eq 0 ]; then
    echo "Run this as the printer's user; it calls sudo itself." >&2
    exit 1
fi
if [ ! -f "$NGINX_SITE" ]; then
    echo "$NGINX_SITE not found (set NGINX_SITE)." >&2
    exit 1
fi

# the sidebar entry, other entries untouched
navi() {
    python3 - "$NAVI" "$1" "$HREF" <<'EOF'
import json, os, sys
path, action, href = sys.argv[1:]
items = []
if os.path.exists(path):
    with open(path) as f:
        items = json.load(f)
items = [i for i in items if i.get("href") != href]
if action == "add":
    items.append({"title": "Motor tuning", "href": href, "target": "_self",
                  "position": 96,
                  "icon": "M3,17V19H9V17H3M3,5V7H13V5H3M13,21V19H21V17H13V15"
                          "H11V21H13M7,9V11H3V13H7V15H9V9H7M21,13V11H11V13H21"
                          "M15,9H17V7H21V5H17V3H15V9Z"})
os.makedirs(os.path.dirname(path), exist_ok=True)
with open(path + ".tmp", "w") as f:
    json.dump(items, f, indent=2)
os.replace(path + ".tmp", path)
EOF
}

has_block() { grep -qF "$BEGIN" "$NGINX_SITE"; }
copy="$NGINX_SITE.k2mt-$(date +%Y%m%d-%H%M%S).bak"
strip() {     # the site without our block, on stdout
    awk -v b="$BEGIN" -v e="$END" \
        '$0 ~ b {skip = 1} !skip {print} $0 ~ e {skip = 0; next}' "$NGINX_SITE"
}
apply() {     # new site text in $1; reverted when nginx refuses it
    $SUDO cp -p "$NGINX_SITE" "$copy"
    $SUDO tee "$NGINX_SITE" < "$1" > /dev/null
    if ! $SUDO $NGINX_CHECK; then
        $SUDO cp -p "$copy" "$NGINX_SITE"
        echo "nginx refused the change; $NGINX_SITE restored." >&2
        exit 1
    fi
    $SUDO $NGINX_RELOAD
    echo "changed $NGINX_SITE (previous copy: $copy)"
}
tmp="$(mktemp)"
trap 'rm -f "$tmp"' EXIT

if [ "$remove" -eq 1 ]; then
    if has_block; then
        strip > "$tmp"
        apply "$tmp"
    fi
    $SUDO rm -f "$SNIPPET"
    if [ -f "$NAVI" ]; then
        navi remove
    fi
    echo "panel removed"
    exit 0
fi

if ! grep -q '^[[:space:]]*location / {' "$NGINX_SITE"; then
    echo "no 'location / {' in $NGINX_SITE: add the include by hand." >&2
    exit 1
fi
cat > "$tmp" <<EOF
# K2 motor tuning page (k2-motor-tuning/web/install-panel.sh)
location ^~ $HREF {
    alias $WEB/;
    index index.html;
    add_header Cache-Control "no-cache";
}
location = ${HREF%/} {
    return 301 $HREF;
}
EOF
$SUDO install -m 644 "$tmp" "$SNIPPET"
# always rewritten and reloaded, so a changed snippet takes effect too
strip | awk -v b="$BEGIN" -v e="$END" -v inc="$SNIPPET" '
    !done && /^[[:space:]]*location \/ \{/ {
        print "    " b; print "    include " inc ";"; print "    " e
        done = 1
    }
    {print}' > "$tmp"
apply "$tmp"
navi add
echo "panel at http://<printer>$HREF and in Mainsail's sidebar"
