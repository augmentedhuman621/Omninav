#!/usr/bin/env bash
# Create the stable device name /dev/ttySTM32 for the A-02 STM32 board (CH340, USB 1a86:7523).
#
# Run on the VM after passing the CH340 through:
#   sudo bash setup_stm32_link.sh
# Then:  ls -l /dev/ttySTM32
#
# The lidar on this robot is another CH340 (1a86:7522), so the rule matches the
# product id and never touches the lidar.
set -euo pipefail

RULE=/etc/udev/rules.d/99-omninav-stm32.rules

echo "-- USB serial devices currently present:"
found=0
for t in /dev/ttyUSB* /dev/ttyACM*; do
  [ -e "$t" ] || continue
  found=1
  props="$(udevadm info -q property -n "$t" 2>/dev/null || true)"
  vid="$(sed -n 's/^ID_VENDOR_ID=//p' <<<"$props" | head -n 1)"
  pid="$(sed -n 's/^ID_MODEL_ID=//p' <<<"$props" | head -n 1)"
  serial="$(sed -n 's/^ID_SERIAL_SHORT=//p' <<<"$props" | head -n 1)"
  printf '   %s  vendor=%s product=%s serial=%s\n' "$t" "${vid:-?}" "${pid:-?}" "${serial:-?}"
done
[ "$found" = 1 ] || echo "   (none) - is the CH340 attached to this VM?"

echo "-- writing $RULE"
sudo tee "$RULE" >/dev/null <<'EOF'
# OmniNav A-02 STM32 (CH340, 1a86:7523) -> stable name used by stm32_bridge
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", GROUP="dialout", MODE="0660", SYMLINK+="ttySTM32"
EOF

sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
sleep 1

if [ -L /dev/ttySTM32 ]; then
  echo "-- OK: /dev/ttySTM32 -> $(readlink -f /dev/ttySTM32)"
  ls -l /dev/ttySTM32
else
  echo "!! /dev/ttySTM32 was not created." >&2
  echo "   If no 1a86:7523 device is listed above, the board is not attached to this VM." >&2
  echo "   If two 1a86:7523 devices are listed, pin the rule by KERNELS (udevadm info -q path -n /dev/ttyUSBx)." >&2
  exit 1
fi

if ! id -nG "$USER" | tr ' ' '\n' | grep -qx dialout; then
  echo "!! $USER is not in the dialout group." >&2
  echo "   Run:  sudo usermod -aG dialout $USER   then log out and back in." >&2
else
  echo "-- user $USER is in dialout"
fi
