#!/usr/bin/env bash
# Create the stable device name /dev/ttySTM32 for the STM32 serial link.
#
# Two supported physical paths (both end up on USART1 = PA9/PA10):
#   * the board's own "USB转串口" port (on-board CH340C, USB 1a86:7523), or
#   * an external USB-TTL adapter wired to PA9/PA10 -- see README.txt.
#
# Run on the VM after passing the USB device through:
#   sudo bash setup_stm32_link.sh
# With several serial devices attached, pin one by its lsusb ids:
#   sudo VIDPID=10c4:ea60 bash setup_stm32_link.sh
# Then:  ls -l /dev/ttySTM32
set -euo pipefail

RULE=/etc/udev/rules.d/99-omninav-stm32.rules

echo "-- serial devices currently present:"
devs=()
for t in /dev/ttyUSB* /dev/ttyACM*; do
  [ -e "$t" ] || continue
  props="$(udevadm info -q property -n "$t" 2>/dev/null || true)"
  vid="$(sed -n 's/^ID_VENDOR_ID=//p' <<<"$props" | head -n 1)"
  pid="$(sed -n 's/^ID_MODEL_ID=//p' <<<"$props" | head -n 1)"
  model="$(sed -n 's/^ID_MODEL=//p' <<<"$props" | head -n 1)"
  sn="$(sed -n 's/^ID_SERIAL_SHORT=//p' <<<"$props" | head -n 1)"
  printf '   %s  vendor=%s product=%s model=%s serial=%s\n' \
    "$t" "${vid:-?}" "${pid:-?}" "${model:-?}" "${sn:-?}"
  devs+=("$t|${vid:-}|${pid:-}|${model:-}")
done

model=""
if [ -n "${VIDPID:-}" ]; then
  vid="${VIDPID%%:*}"
  pid="${VIDPID#*:}"
  if [ -z "$vid" ] || [ -z "$pid" ] || [ "$vid" = "$VIDPID" ]; then
    echo "!! VIDPID must look like 1a86:7523" >&2
    exit 1
  fi
  echo "-- using VIDPID from the environment: $vid:$pid"
elif [ "${#devs[@]}" -eq 0 ]; then
  echo "!! no /dev/ttyUSB* or /dev/ttyACM* found." >&2
  echo "   Attach the board's CH340 or your USB-TTL adapter to this VM first" >&2
  echo "   (VirtualBox: Devices > USB > <the adapter>)." >&2
  exit 1
elif [ "${#devs[@]}" -eq 1 ]; then
  IFS='|' read -r _dev vid pid model <<<"${devs[0]}"
  echo "-- using the only attached serial device: $_dev ($vid:$pid)"
else
  echo "!! several serial devices attached; pick one explicitly, e.g.:" >&2
  echo "   sudo VIDPID=1a86:7523 bash $0   (ids are printed above)" >&2
  exit 1
fi

if [ -z "$vid" ] || [ -z "$pid" ]; then
  echo "!! could not read the USB ids of the device (udevadm gave nothing)." >&2
  exit 1
fi

echo "-- writing $RULE"
sudo tee "$RULE" >/dev/null <<EOF
# OmniNav STM32 serial link (USART1, PA9/PA10): $vid:$pid ${model}
SUBSYSTEM=="tty", ATTRS{idVendor}=="$vid", ATTRS{idProduct}=="$pid", GROUP="dialout", MODE="0660", SYMLINK+="ttySTM32"
EOF

sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
sleep 1

if [ -L /dev/ttySTM32 ]; then
  echo "-- OK: /dev/ttySTM32 -> $(readlink -f /dev/ttySTM32)"
  ls -l /dev/ttySTM32
else
  echo "!! /dev/ttySTM32 was not created." >&2
  echo "   If no matching device is listed above, it is not attached to this VM." >&2
  echo "   If two adapters share these ids, pin the rule by serial number:" >&2
  echo "   add ATTRS{serial}==\"<ID_SERIAL_SHORT>\" to $RULE" >&2
  exit 1
fi

if ! id -nG "$USER" | tr ' ' '\n' | grep -qx dialout; then
  echo "!! $USER is not in the dialout group." >&2
  echo "   Run:  sudo usermod -aG dialout $USER   then log out and back in." >&2
else
  echo "-- user $USER is in dialout"
fi
