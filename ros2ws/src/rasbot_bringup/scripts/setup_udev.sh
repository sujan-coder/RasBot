#!/usr/bin/env bash
set -euo pipefail

RULE_FILE="/etc/udev/rules.d/99-rasbot.rules"
echo "Installing udev rule to ${RULE_FILE} (requires sudo)..."
sudo tee "${RULE_FILE}" >/dev/null <<'EOF'
# Slamtec RPLIDAR C1 (Silicon Labs CP2102N)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", GROUP="dialout", SYMLINK+="rplidar"
EOF

sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Done. If RPLIDAR is plugged in, verify /dev/rplidar:"
ls -la /dev/rplidar 2>/dev/null || echo "Unplug and replug RPLIDAR USB to create /dev/rplidar."
