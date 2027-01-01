#!/bin/bash
# AGNOS paints its cached logo before the build window opens. Both startup and
# a parked settings change use this same atomic replacement and opt-out.
set -eu -o pipefail
logo="$1"
target=/usr/comma/bg.png
[ -f "$target" ] && [ ! -L "$target" ] && [ -f "$logo" ] && [ ! -L "$logo" ] || exit 1
[ ! -e /data/hlpilot/keep-comma-logo ] || exit 0
cmp -s "$logo" "$target" && exit 0
if [ "${2:-}" = --parked ]; then
  [ "$(cat /data/params/d/IsOffroad)" = 1 ] && [ "$(cat /data/params/d/IsOnroad)" = 0 ] &&
    [ "$(cat /data/params/d/IsEngaged)" = 0 ] || exit 1
fi
mkdir -p /data/hlpilot
[ -f /data/hlpilot/bg.comma.png ] || cp "$target" /data/hlpilot/bg.comma.png
was_ro=0
temp=""
cleanup() {
  if [ -n "$temp" ]; then sudo -n rm -f -- "$temp" || true; fi
  if [ "$was_ro" = 1 ]; then sudo -n mount -o ro,remount /; fi
}
trap cleanup EXIT
options="$(findmnt -n -o OPTIONS /)"
if [[ ",$options," == *,ro,* ]]; then
  sudo -n mount -o rw,remount /
  was_ro=1
fi
temp="$(sudo -n mktemp "$target.XXXXXXXX")"
sudo -n install -m 644 -- "$logo" "$temp"
cmp -s "$logo" "$temp"
sudo -n mv -T -- "$temp" "$target"
temp=""
sync "$target"
echo "HLPilot boot logo installed"
