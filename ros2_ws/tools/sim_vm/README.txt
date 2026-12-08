OmniNav bridge-simulation kit (Gazebo Classic 11 + ROS2 Humble, Ubuntu 22.04 VM)
==============================================================================

Two modes, same bridge node:
  * simulation (default, Steps 1-4 below): fake_stm32.py on a pty, Gazebo renders
    the world, the bridge owns /odom;
  * real board ("Real board mode" near the end): the A-02 STM32 board on
    /dev/ttySTM32, no fake STM32, no Gazebo needed.

What it does
------------
Moves the /cmd_vel -> /odom chain out of the Gazebo plug-in and into the real
production path used on the robot:

  /cmd_vel  ->  stm32_bridge  ->  "V,vx,vy,w" over a pty  ->  fake_stm32.py
                                                                 (STM32 stand-in)
  fake_stm32.py  ->  "E,..." encoder frames  ->  stm32_bridge  ->  /odom + TF odom->base_link

Gazebo only renders the world and moves the robot body; the bridge owns /odom
and the odom->base_link TF, so exactly one publisher is active.

The wheel joints in the URDF are ``continuous`` with almost no damping, so the four
wheels are free to rotate and the planar_move plug-in drags them along: they visibly
roll in Gazebo while the body drives. No controller and no wheel torque are involved
(the drive is kinematic), so the motor -> coupling -> wheel chain stays cosmetic.
If a wheel ever fails to render, pass wheel_joints:=fixed to the launch file as a
fallback (that merges the wheels into base_link, and they stop rolling).

Files
-----
stm32_bridge/         ROS2 package source (rclpy nodes + protocol + kinematics);
                      also holds wheel_joint_states (display-only wheel animation,
                      kept for a future re-enable, not started by this kit)
fake_stm32.py         STM32 stand-in, creates a pty and speaks the serial protocol
libomninav_core.so    x86-64 build of firmware_core (the ONLY source of the mecanum math)
pyserial_vendor/      pyserial 3.5 (BSD-3-Clause, pure Python), used only if the VM
                      has no pyserial and its apt mirror refuses the package
setup_bridge_env.sh   copies the items above into ~/omninav_ws and colcon-builds the package
run_bridge_sim.sh     starts fake_stm32.py on a pty, then starts stm32_bridge on that pty
run_bridge_real.sh    real board: starts stm32_bridge on /dev/ttySTM32 (no fake STM32)
setup_stm32_link.sh   one-off: udev rule that exposes the board's CH340 as /dev/ttySTM32
check_odom.sh         graph probe (environment + nodes + topics + /odom count)
check_odom.py         the rclpy part of check_odom.sh (also usable on its own)
check_model.sh        deployment probe: mesh bytes/md5, URDF marker counts, installed
                      share vs source copy, and the spawned model's link poses in Gazebo
README.txt            this file

Steps
-----
0. Stop any running Gazebo launch first (Ctrl+C in the terminal that runs it).

1. Install / rebuild the bridge package (one-off, safe to re-run):

     bash /media/sf_vmshare/omninav_bridge_sim/setup_bridge_env.sh

   It creates ~/omninav_ws/{src,tools,lib}, copies the files, installs pyserial
   if missing (it may ask for the VM password), and runs colcon build.

2. Start Gazebo with the plug-in odom switched OFF (new terminal A):

     source /opt/ros/humble/setup.bash
     source ~/omninav_ws/install/setup.bash
     export GAZEBO_MODEL_DATABASE_URI=
     ros2 launch omninav_sim gazebo.launch.py gui:=false gazebo_odom:=false

   Note: setup_bridge_env.sh also refreshes ~/omninav_ws/src/omninav_sim from the
   copy next to this kit, because bridge mode needs the new gazebo_odom launch
   argument. If that copy is missing, re-copy it yourself:
     bash /media/sf_vmshare/setup_sim_env.sh

3. Start the fake STM32 + bridge (new terminal B):

     bash /media/sf_vmshare/omninav_bridge_sim/run_bridge_sim.sh

   It prints "PTY_SLAVE=/dev/pts/N" first (from fake_stm32.py), then starts the
   bridge on that pty. Ctrl+C stops both. In Gazebo the robot now drives
   forward/backward/sideways from /cmd_vel (the body is moved by the plug-in, the
   odom chain runs through the bridge).

   To confirm that the workspace really holds the current model, run:
     bash /media/sf_vmshare/omninav_bridge_sim/check_model.sh

4. Verify (new terminal C):

     source /opt/ros/humble/setup.bash
     source ~/omninav_ws/install/setup.bash
     ros2 topic hz /odom                 # ~50 Hz, from stm32_bridge
     ros2 run tf2_ros tf2_echo odom base_link
     ros2 topic hz /scan                 # ~10 Hz, from Gazebo
     timeout 3 ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
     ros2 topic echo --once /odom --field pose.pose.position

   Expected: after the 3 s move, odom position.x is about 0.6 m (open loop; the
   bridge integrates encoder counts reported by the fake STM32).

Real board mode (A-02 STM32 instead of fake_stm32.py)
-----------------------------------------------------
Use this when the actual robot has to be driven from ROS 2: the bridge talks to
the A-02 firmware over the board's CH340 USB-serial. No Gazebo, no fake STM32.

The A-02 firmware (v0.29+) prints "V,vx,vy,w" frames straight on USART1 from the
production parser, answers "reset" with "A,reset", and streams 50 Hz "E,..."
frames (4 wheel speeds in mm/s + 4 cumulative distances in mm). A "V" frame
auto-arms the firmware, so the bridge does not need a manual 'g'/'enable'.

Alternative link: external USB-TTL adapter on USART1
----------------------------------------------------
If only a USB-TTL adapter (USB on one end, pins on the other) is at hand, wire
it to USART1 instead of using the board's USB port:

  adapter TXD --[ 1 kOhm ]--> PA10   USART1_RX. PA10 also carries the on-board
                                     CH340C TXD, which idles driven HIGH, so the
                                     series resistor keeps the two push-pull
                                     outputs from fighting (~3 mA instead of tens
                                     of mA); the adapter still pulls PA10 to a
                                     valid low and 115200 is unaffected.
  adapter RXD --------------> PA9    USART1_TX; a second receiver is harmless.
  adapter GND --------------> board GND
  adapter VCC/5V/3V3 -------> leave open (the board has its own supply)
  adapter level jumper -----> 3.3 V if selectable (5 V also works: PA10 is FT)

  * Keep the board's own "USB转串口" port UNPLUGGED. With no USB host attached
    the CH340C only holds PA10 idle-high, which is exactly what the series
    resistor covers; plugging both would put a second master on the same UART.
  * B0/B1 jumpers must both stay at 0. B0=1 boots the chip into the serial
    bootloader, which prints nothing on USART1 and looks like a dead board
    (06_STM32下位机开发方案.md section 10, pit 20). P5 (USART2/RS485) is not
    involved: the A-02 firmware never initialises USART2, so PA2/PA3 stay silent.
  * The adapter chip decides the USB ids: classic CH340 = 1a86:7523, CP2102 =
    10c4:ea60, FT232 = 0403:6001, PL2303 = 067b:2303, CH340K = 1a86:7522.
    setup_stm32_link.sh detects the attached device by itself and generates the
    matching rule; when several devices are attached, pass VIDPID=<vid>:<pid>
    (ids come from "lsusb").
  * Everything downstream is unchanged: run_bridge_real.sh still opens
    /dev/ttySTM32 and the same 115200 8N1 protocol applies.

0. On the Windows host: close whatever holds COM6 (serial_console.py,
   a02_wheel_raw_check.py, ...). Only one side may own the port.
   The VM runs on VirtualBox. Attach the board through the VM menu:
   Devices > USB > "USB-SERIAL CH340" (vendor 1a86, product 7523). It is
   captured from the host as soon as you click it.
   One-off VirtualBox setup, if the entry is missing or greyed out:
     * install the VirtualBox Extension Pack on the host and the matching
       Guest Additions in the guest;
     * VM settings > USB: tick "Enable USB Controller" and pick USB 3.0 (xHCI),
       then add a USB filter for 1a86:7523 (optional but makes it auto-attach);
     * the lidar is a different CH340 (1a86:7522); the STM32 board is 1a86:7523.
   In the guest, "lsusb" must show "1a86:7523" before /dev/ttyUSB* appears.

   Shared folder: the kit paths below assume VirtualBox auto-mounts the host
   folder E:\vmshare as /media/sf_vmshare (VM settings > Shared Folders, name
   "vmshare", Mount point /media/sf_vmshare, Auto-mount on). The guest user
   must be in the "vboxsf" group:
     sudo usermod -aG vboxsf $USER      (log out/in once)
   If the kit lives somewhere else, the scripts work from any path, e.g.:
     KIT=$(dirname "$(find /media /mnt -maxdepth 3 -name run_bridge_real.sh 2>/dev/null | head -n 1)")
     bash "$KIT/run_bridge_real.sh"

1. In the VM, create the stable device name (once per VM):

     ls -l /dev/ttyUSB*                  # the board should be listed
     sudo bash /media/sf_vmshare/omninav_bridge_sim/setup_stm32_link.sh
     ls -l /dev/ttySTM32                 # -> symlink to ttyUSBx

   It installs /etc/udev/rules.d/99-omninav-stm32.rules for the attached adapter
   (auto-detected; pass VIDPID=<vid>:<pid> when several devices are attached),
   and warns if your user is missing from the "dialout" group (then run
   "sudo usermod -aG dialout $USER" and log out/in).

2. Start the bridge (terminal A, one-off setup_bridge_env.sh from Step 1 is
   still required because the bridge package and the C core live in the ws):

     bash /media/sf_vmshare/omninav_bridge_sim/run_bridge_real.sh

   Expected: "-- real STM32 on /dev/ttySTM32 @ 115200 8N1", then
   "Serial bridge ready: /dev/ttySTM32 @ 115200 8N1, L=300 mm, ...",
   then "Sent reset (1/3)(2/3)(3/3)" and the firmware answers A,reset.

3. Verify (terminal B):

     bash /media/sf_vmshare/omninav_bridge_sim/check_odom.sh
     ros2 topic hz /odom                          # ~50 Hz
     ros2 run tf2_ros tf2_echo odom base_link
     ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"

   Position x must grow; twist.twist.linear.x should read ~0.2 while publishing.
   The bridge republishes V,0,0,0 300 ms after the last /cmd_vel, so the robot
   stops by itself. Without the 12 V battery the wheels will not turn and odom
   stays near zero, but the link, the reset ACKs and the 50 Hz E frames are
   still fully verifiable.

SAFETY / caveats specific to the real board:
  * DTR/RTS: opening a serial port normally asserts both modem lines (pyserial
    defaults _dtr_state/_rts_state to True and applies them when dsrdtr/rtscts
    are off), and on this STM32F103 board the CH340 DTR/RTS feed the one-key
    download circuit (BOOT0/NRST), so an asserted line can reset the MCU or hold
    it in the serial bootloader. stm32_bridge now deasserts dtr/rts right after
    open; if you open the port with any other tool, do the same (Windows:
    DtrEnable=false, RtsEnable=false BEFORE Open()). If you copied this kit
    before 2026-12-07, re-run setup_bridge_env.sh so the ws package is rebuilt
    with the fix.
  * Keep the robot lifted for the first /cmd_vel test: the firmware auto-arms on
    the first V frame and the wheels will spin at the commanded speed.
  * While the bridge owns the port, the firmware's text CLI is locked for 2 s
    after every protocol frame, so the A-02 console cannot be used at the same
    time; the few "reset" characters the bridge sends still leak into the CLI
    parser and may print harmless A02 text lines.
  * The A-02 board emits no "B,..." battery frames, so /battery_state stays
    silent (no error); "A,..." frames go to /diagnostics at 1 Hz.
  * Only one /odom owner: do not run run_bridge_sim.sh or Gazebo's
    gazebo_odom at the same time as run_bridge_real.sh.
  * Geometry: run_bridge_real.sh passes half_wheelbase_mm:=100 and
    half_track_mm:=105, matching the A-02 firmware constants
    (APP_ODOM_HALF_BASE_MM / APP_ODOM_HALF_TRACK_MM, CAD 200/210 mm) so the
    upper and lower computers interpret "V" and "E" frames with the same lever
    arm. The C-core default is still the 150/150 placeholder (contract section
    6); if you change one side, change the other too, otherwise /odom yaw is
    off by the (firmware L / bridge L) ratio. These numbers are still to be
    tape-measured; override both with -p if the real chassis differs.

Troubleshooting
---------------
* apt says "403 Forbidden" for python3-serial, or "pyserial still missing" ->
    This VM's apt mirror is blocked. The kit already carries pyserial 3.5 in
    pyserial_vendor/, and setup_bridge_env.sh installs it into
    ~/omninav_ws/lib/pyserial_vendor with no network; run_bridge_sim.sh puts
    that directory on PYTHONPATH. Just re-run setup_bridge_env.sh.
* "ModuleNotFoundError: No module named 'stm32_bridge'" ->
    fake_stm32.py must sit in ~/omninav_ws/tools/ and the package in
    ~/omninav_ws/src/stm32_bridge/. Re-run setup_bridge_env.sh.
* "CoreLibraryNotFound" -> export OMNINAV_CORE_SO=~/omninav_ws/lib/libomninav_core.so
    (run_bridge_sim.sh already exports it for both processes it starts).
* "No module named 'serial'" -> sudo apt-get install -y python3-serial
* The robot body shows up in gzclient but a wheel (or another mesh part) is
  missing, or the model looks like an older revision ->
     Run check_model.sh first: it prints the installed mesh sizes/md5 and compares
     the installed share copy with ~/omninav_ws/src/omninav_sim. If they differ,
     the launch is still using a stale install: re-run setup_bridge_env.sh.
     Mesh visuals that never render in Gazebo Classic are otherwise a renderer
     limit (Ogre draws with 16-bit index buffers when the GL driver does not
     advertise 32-bit ones, so a single mesh above ~65k vertices can silently
     disappear; this VM renders in software). The wheel meshes are decimated to
     ~7.8k triangles for that reason.
* /odom published twice / TF warnings about multiple publishers ->
    Gazebo was started without gazebo_odom:=false. Restart it with that flag.
* "ros2 topic hz /odom" prints "topic [/odom] does not appear to be published
  yet" -> run the graph probe instead of the ros2 CLI:
      bash /media/sf_vmshare/omninav_bridge_sim/check_odom.sh
  It does not depend on the ros2 CLI daemon and prints ROS_DOMAIN_ID /
  RMW_IMPLEMENTATION, the discovered nodes, and the /odom message count.
  Most likely causes, in order:
    a) the terminal that runs run_bridge_sim.sh was closed or Ctrl+C'ed (it is
       the only /odom publisher, and closing it stops both processes);
    b) this terminal's ROS_DOMAIN_ID or RMW_IMPLEMENTATION differs from the
       bridge terminal's (they are printed by both run_bridge_sim.sh and
       check_odom.sh -- compare the two lines and export the same values);
    c) Gazebo was not restarted with gazebo_odom:=false (the old plug-in then
       competes for /odom).
* Bridge floods "measured E-frame interval ... far exceeds the nominal period
  20.0 ms" -> diagnostic only. The bridge integrates odometry with the
  contract's nominal 20 ms, never with the measured interval, so the pose stays
  correct; the warnings mean the VM occasionally starves the fake STM32 thread
  (Gazebo software rendering). Ignore, or reduce Gazebo load.
* Bridge reports serial timeouts -> make sure no other program opened the pty;
    restart run_bridge_sim.sh (the pty path changes every run).

Real-board mode specific:
* run_bridge_real.sh says "/dev/ttySTM32 does not exist" -> the CH340 is not
    attached to the VM (VirtualBox: Devices > USB > USB-SERIAL CH340; check
    "lsusb" inside the guest) or the udev rule was never installed:
    sudo bash setup_stm32_link.sh.
* The kit is not under /media/sf_vmshare (different shared-folder name or a
    copied tree) -> the scripts are path-independent, run them from wherever
    the kit lives. find /media /mnt -maxdepth 3 -name run_bridge_real.sh
* "Permission denied: '/dev/ttySTM32'" -> add yourself to dialout:
    sudo usermod -aG dialout $USER, then log out and back in ("newgrp dialout"
    only patches the current shell).
* "Serial bridge ready" but no E frames / no /odom -> the board is not running
    the A-02 v0.29+ firmware, the baud is wrong, or the port is still owned by
    Windows (close the bench tools first; COM6 must be released before the USB
    device can be attached to the VM). Check with:
      bash /media/sf_vmshare/omninav_bridge_sim/check_odom.sh
* Wheels do not move although /odom works -> the 12 V battery is off (the STM32
    is USB-powered, the motors are not) or the outputs were never armed; a V
    frame should auto-arm, verify with the bench tool once the VM releases the
    port.
