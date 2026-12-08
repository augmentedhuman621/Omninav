#!/usr/bin/env bash
# OmniNav REAL-BOARD bridge: real STM32 (A-02 firmware) on /dev/ttySTM32, stm32_bridge owns /odom.
#
# Difference from run_bridge_sim.sh: no fake_stm32.py, no pty. The bridge talks to the
# physical board over the CH340 USB-serial that must be attached to this VM as
# /dev/ttySTM32 (see setup_stm32_link.sh and README.txt).
#
# Prerequisite (once):  bash setup_bridge_env.sh
# Prepare the device name:  sudo bash setup_stm32_link.sh
# Then in this terminal:    bash run_bridge_real.sh
# Check in another terminal: bash check_odom.sh   -> /odom ~50 Hz from stm32_bridge
#
# SAFETY: the A-02 firmware auto-arms on the first "V" frame, and the bridge sends
# V,0,0,0 within 300 ms of start. Publishing /cmd_vel WILL spin the wheels.
# Keep the robot lifted (or the wheels free) until the direction is verified.
set -euo pipefail

KIT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${OMNINAV_WS:-$HOME/omninav_ws}"
CORE_SO="$WS/lib/libomninav_core.so"
DEV="${OMNINAV_STM32_DEV:-/dev/ttySTM32}"
BAUD="${OMNINAV_STM32_BAUD:-115200}"

[ -f "$CORE_SO" ] || { echo "!! $CORE_SO missing; run setup_bridge_env.sh first" >&2; exit 1; }
[ -f "$WS/install/setup.bash" ] || { echo "!! $WS/install/setup.bash missing; run setup_bridge_env.sh first" >&2; exit 1; }

# The bridge loads the C core library from here.
export OMNINAV_CORE_SO="$CORE_SO"

# --- device checks (before ROS is started, so failures are readable) ----------
if [ ! -e "$DEV" ]; then
  echo "!! $DEV does not exist." >&2
  echo "   Attach the board's CH340 (USB 1a86:7523) or your USB-TTL adapter to" >&2
  echo "   this VM first. VirtualBox: menu Devices > USB > the matching entry" >&2
  echo "   (for the board port the Windows host must release COM6; enable the" >&2
  echo "   USB 2.0/3.0 controller and the Extension Pack once in VM settings)." >&2
  echo "   Then run:  sudo bash $KIT_DIR/setup_stm32_link.sh" >&2
  echo "   Devices currently present:" >&2
  ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null >&2 || echo "   (none)" >&2
  exit 1
fi
if [ ! -c "$DEV" ] && [ ! -L "$DEV" ]; then
  echo "!! $DEV is not a character device (or symlink):" >&2
  ls -l "$DEV" >&2
  exit 1
fi
case "$DEV" in
  *ttyUSB*|*ttyACM*)
    echo "!! refusing $DEV: contract section 2 forbids ttyUSBx / ttyACMx." >&2
    echo "   Use the stable name /dev/ttySTM32 (sudo bash $KIT_DIR/setup_stm32_link.sh)." >&2
    exit 1;;
esac
[ -r "$DEV" ] && [ -w "$DEV" ] || {
  echo "!! $DEV is not readable/writable by $USER." >&2
  echo "   Add yourself to dialout:  sudo usermod -aG dialout $USER   (then log out and back in)" >&2
  ls -l "$DEV" >&2
  exit 1
}

# ROS 2 Humble's setup.bash reads AMENT_TRACE_SETUP_FILES without a default and
# aborts under 'set -u', so relax nounset just around sourcing.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

echo "== ROS env: ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset, default 0>} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<unset, default rmw_fastrtps_cpp>} =="

PY_VENDOR="$WS/lib/pyserial_vendor"
if [ -d "$PY_VENDOR" ]; then
  export PYTHONPATH="$PY_VENDOR${PYTHONPATH:+:$PYTHONPATH}"
  echo "-- pyserial: $PY_VENDOR"
fi
python3 -c 'import serial; print("-- pyserial", serial.__version__, "from", serial.__file__)'

echo "-- real STM32 on $DEV @ $BAUD 8N1"
ls -l "$DEV"
echo "-- start stm32_bridge (owner of /odom + TF odom->base_link); Ctrl+C stops it"
echo "   NOTE: any /cmd_vel now spins the motors."
echo "   Geometry: half_wheelbase_mm=100 half_track_mm=105 (same as A-02 firmware constants)"

# ★ Keep half_wheelbase_mm / half_track_mm equal to the firmware's
#   APP_ODOM_HALF_BASE_MM (100) and APP_ODOM_HALF_TRACK_MM (105). The firmware
#   interprets the incoming "V,vx,vy,w" with those numbers, and the bridge must
#   interpret the "E" distances with the same lever arm, or /odom yaw is scaled
#   by (firmware L / bridge L). The C core default is still the 150/150
#   placeholder from contract section 6; the real chassis still needs a
#   tape-measure calibration, after which both sides must be updated together.
exec ros2 run stm32_bridge stm32_bridge --ros-args \
  -p serial_port:="$DEV" \
  -p baudrate:="$BAUD" \
  -p send_reset_on_start:=true \
  -p publish_tf:=true \
  -p odom_topic:=odom \
  -p cmd_vel_topic:=cmd_vel \
  -p half_wheelbase_mm:=100 \
  -p half_track_mm:=105
