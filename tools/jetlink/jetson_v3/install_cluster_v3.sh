#!/bin/bash
# Run from an unpacked WIP-FR host bundle in /opt/hl-cluster on a paired V3 Jetson.
set -eu
root=/opt/hl-cluster
units="$root/tools/jetlink/jetson_v3"
test "$(id -u)" = 0
test -x /usr/lib/xorg/Xorg
test -x /opt/carrot-jetlink/venv/bin/python3
test -f "$root/openpilot/selfdrive/carrot/cluster/cluster_layout3_draw.py"
test -f "$root/openpilot/selfdrive/navdy/ambient_scene.py"
test -f "$root/tools/jetlink/xorg_auth.py"
test -f /opt/hl-jetson-usb/sshd_config
id jetlink >/dev/null
# The paired USB host service reads this opt-in on its next boot.
if cmp -s "$units/host.py" /opt/hl-jetson-usb/host.py; then
  touch /opt/hl-jetson-usb/acc-usb
fi
install -m644 "$units/hl-cluster.service" "$units/hl-cluster-xorg.service" /etc/systemd/system/
echo 'd /run/hl-cluster 0700 jetlink jetlink -' > /etc/tmpfiles.d/hl-cluster.conf
systemd-tmpfiles --create /etc/tmpfiles.d/hl-cluster.conf
# A panel present during cold boot or plugged in later starts graphics without waiting for N16 or Internet.
echo 'SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="1cbe", ATTR{idProduct}=="0092", GROUP="plugdev", MODE="0660", TAG+="systemd", ENV{SYSTEMD_WANTS}+="hl-cluster.service"' > /etc/udev/rules.d/73-hl-cluster.rules
systemctl daemon-reload
udevadm control --reload-rules
systemctl enable hl-cluster.service
systemctl restart hl-cluster.service
