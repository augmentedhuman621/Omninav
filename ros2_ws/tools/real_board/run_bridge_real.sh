#!/usr/bin/env bash
# Run stm32_bridge against the REAL A-02 chassis over a USB serial adapter.
#
# Usage:
#   bash run_bridge_real.sh [/dev/ttyUSB0]
#
# The geometry below must match the firmware (A-02 v0.24 and newer):
#   APP_ODOM_HALF_BASE_MM 100, APP_ODOM_HALF_TRACK_MM 105, polarities +1/+1.
# If they disagree the wheels still move, but /odom turns translation into yaw.
set -euo pipefail

PORT="${1:-/dev/ttyUSB0}"
BAUD="${BAUD:-115200}"
WS="${OMNINAV_WS:-$HOME/omninav_ws}"

if [ ! -e "$PORT" ]; then
  echo "!! $PORT does not exist."
  echo "   1) plug the CH340 USB cable into the PC and pass it to this VM"
  echo "      VirtualBox: Devices -> USB -> 'QinHeng Electronics CH340 ...'"
  echo "   2) then check: ls -l /dev/ttyUSB* /dev/ttyACM*"
  echo "   (the ST-Link is a different device and is not needed here)"
  exit 1
fi

if [ ! -f "$WS/install/setup.bash" ]; then
  echo "!! $WS/install/setup.bash is missing: run setup_bridge_env.sh first (it builds"
  echo "   stm32_bridge into $WS)."
  exit 1
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

echo "== stm32_bridge on $PORT @ $BAUD, geometry 100/105 mm =="
echo "== publish_tf=true, reset on start =="

exec ros2 run stm32_bridge stm32_bridge --ros-args \
  -p serial_port:="$PORT" \
  -p baudrate:="$BAUD" \
  -p publish_tf:=true \
  -p send_reset_on_start:=true \
  -p half_wheelbase_mm:=100 \
  -p half_track_mm:=105
