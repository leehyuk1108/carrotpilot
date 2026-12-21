#!/usr/bin/env bash
# Stage a verified kit in a Linux_for_Tegra R39.2.1 rootfs before the manufacturer flash step.
set -euo pipefail
src=$(cd -- "$(dirname -- "$0")" && pwd -P)
if [[ $# -ne 2 || ( "$1" != nx && "$1" != nano ) || "$(uname -s)" != Linux || $EUID -ne 0 ]]; then
  echo "Usage: sudo bash prepare-bsp.sh nx|nano /path/to/Linux_for_Tegra" >&2
  exit 1
fi
bsp=$(cd -- "$2" && pwd -P)
root="$bsp/rootfs"
if [[ ! -f "$bsp/apply_binaries.sh" || ! -d "$root/opt" || -L "$root" || -L "$root/opt" || ! -f "$src/request-$1.json" ]]; then
  echo "Expected prepared Linux_for_Tegra rootfs and request-$1.json. See README.md." >&2
  exit 1
fi
grep -q '^# R39 (release), REVISION: 2\.1,' "$root/etc/nv_tegra_release"
(cd "$src"; sha256sum -c CONTENTS.sha256)
dest="$root/opt/hl-jetson-kit"
if [[ -e "$dest" || -L "$dest" ]]; then
  echo "Preserving existing staged kit" >&2
  exit 1
fi
temp=$(mktemp -d "$root/opt/.hl-jetson-kit.XXXXXX")
chmod 755 "$temp"
for name in host.py install.py install-n16.sh request-"$1".json README.md; do
  install -m 0644 "$src/$name" "$temp/$name"
done
install -m 0644 "$src"/jetlink-server-*.tar.gz "$src"/jetlink-server-*.tar.gz.sha256 "$temp/"
mv -T "$temp" "$dest"
echo "Staged /opt/hl-jetson-kit for $1. No disks or firmware were flashed."
echo "After boot: cd /opt/hl-jetson-kit && sudo /usr/bin/python3 -I install.py usb"
