"""Minimal interactive serial console for the STM32 bench (Windows, no GUI).

Why this exists: the Windows host has no serial assistant installed (no XCOM /
SSCOM / PuTTY), and the STM32 bench firmware is driven by *single characters*
on USART1 (on-board CH340): 'm' within 3 s of reset enters the motor bench,
then 'q' skips the pin probe, then '+', 'g', 'f', 'r', 's', 'b' jog one wheel.

Every key you press is sent as one raw byte, immediately, with no newline - that
is exactly what the firmware expects. Received bytes are printed line by line.

Usage (from a normal PowerShell prompt):
    D:\\python\\python.exe "E:\\...\\stm32_fw\\tools\\serial_console.py"
    ...\\serial_console.py --list                      # list COM ports
    ...\\serial_console.py --port COM6 --send m         # send 'm' on connect
    ...\\serial_console.py --port COM6 --send m --auto-reset   # RST via DTR

A-02 single-wheel firmware (OMNINAV_APP_SINGLE_WHEEL=1) needs a heartbeat:
its 200 ms command timeout revokes the output as soon as no valid character
arrives, so --a02 or --auto-hb makes the console send 'k' continuously:
    ...\\serial_console.py --a02 --reset --for 60
    then: 1 (wheel) -> f (dir) -> + + (10%) -> g (arm) -> watch it turn

Notes:
  * default port is auto-detected as the CH340 (USB VID:PID 1A86:7523);
  * DTR/RTS are deasserted right after opening, because the on-board CH340 is
    wired to the one-key-download circuit - leave them alone and use the RESET
    button instead of relying on DTR;
  * Ctrl+C quits.
"""

from __future__ import annotations

import argparse
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover - dependency hint
    print("pyserial is missing. Install it once with:  python -m pip install pyserial")
    raise SystemExit(2)


CH340_VIDPID = "1A86:7523"


def find_ch340() -> str | None:
    for port in list_ports.comports():
        hwid = (port.hwid or "").upper()
        if CH340_VIDPID in hwid:
            return port.device
    return None


def print_ports() -> None:
    ports = list(list_ports.comports())
    if not ports:
        print("no COM port found - is the STM32 USB cable plugged in?")
        return
    for port in ports:
        marker = "  <== CH340 (STM32 board)" if CH340_VIDPID in (port.hwid or "").upper() else ""
        print(f"{port.device:8s} {port.description}{marker}")


# (gap before this step in ms, keys sent, title, [what to measure / expected value])
# The sequence walks one wheel through every power state, so a multimeter can be
# held on a single node per step instead of juggling keypresses and probes.
DIAG_STEPS: list[tuple[int, bytes, str, list[str]]] = [
    (
        1000,
        b"++",
        "STEP 1/5  duty=10%, STBY=0 (motor disabled)   keys: + +",
        [
            "TB6612 VM   <-> GND :  11.1..12.6 V  (12 V rail: pack, A/B strips, switch)",
            "TB6612 VCC  <-> GND :  3.3 V         (**logic** supply - chip is dead without it)",
            "TB6612 STBY <-> GND :  0 V",
            "TB6612 PWMA <-> GND :  0 V",
        ],
    ),
    (
        9000,
        b"g",
        "STEP 2/5  STBY=1, duty=10%, FWD   key: g",
        [
            "TB6612 STBY <-> GND :  3.3 V   (0 V => PE15 / D12 wire not reaching STBY)",
            "TB6612 PWMA <-> GND :  ~0.33 V (0 V => PE9 / D6 wire not reaching PWMA)",
            "TB6612 AIN1 : 3.3 V,  AIN2 : 0 V",
            "AO1 <-> AO2        :  ~+1.2 V  (0 V with STBY high => no VM or dead chip)",
        ],
    ),
    (
        9000,
        b"r",
        "STEP 3/5  STBY=1, duty=10%, REVERSE   key: r",
        [
            "TB6612 AIN1 : 0 V,  AIN2 : 3.3 V",
            "AO1 <-> AO2        :  ~-1.2 V  (sign flips => direction path is fine)",
        ],
    ),
    (
        9000,
        b"++++",
        "STEP 4/5  duty=30%, reverse   keys: + + + +   (the wheel should turn now)",
        [
            "TB6612 PWMA <-> GND :  ~1.0 V",
            "AO1 <-> AO2        :  ~-3.6 V",
            "wheel              :  spinning slowly backwards",
        ],
    ),
    (
        9000,
        b"s",
        "STEP 5/5  stop (coast)   key: s",
        [
            "TB6612 STBY <-> GND :  0 V,  AO1/AO2 : ~0 V",
            "wheel              :  coasts down",
        ],
    ),
]

DIAG_VERDICT = """\
[DIAG] finished - fill this in and send it back:
   VM=____ V   VCC=____ V   STBY=____ V   PWMA=____ V   AIN1=____ V   AIN2=____ V   AO1-AO2=____ V
[DIAG] quick readings:
   VM=0  -> 12 V never reaches TB6612 (pack / A-B strips / switch / VM wire)
   VCC=0 -> TB6612 logic supply missing, wire VCC to 3.3 V
   STBY=0 @ step 2 -> PE15 (D12) does not reach TB6612 STBY
   PWMA=0 @ step 2 -> PE9 (D6) does not reach PWMA (13-wire header positions were never verified)
   AO1-AO2=0 with STBY high and PWM present -> VM missing or TB6612 damaged
   AO1-AO2 swings fine but no motion -> motor wires (white M+ / red M-) or motor itself
Manual keys work again after this block."""


def main() -> int:
    parser = argparse.ArgumentParser(description="STM32 bench serial console (single-char commands)")
    parser.add_argument("--port", help="COM port, e.g. COM6 (default: auto-detect CH340)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--send", help="send this text right after connecting (no newline added)")
    parser.add_argument("--list", action="store_true", help="list COM ports and exit")
    parser.add_argument("--quiet-connect", action="store_true", help="do not print the connect banner")
    parser.add_argument(
        "--auto-bench",
        action="store_true",
        help="send 'm' automatically as soon as the '[boot] press m ... within 3 s' prompt appears",
    )
    parser.add_argument(
        "--reset",
        action="store_true",
        help="pulse DTR after opening to reset the MCU (same as pressing RESET on the board)",
    )
    parser.add_argument(
        "--skip-probe",
        action="store_true",
        help="send 'q' automatically when bench stage B (pin probe) starts, to go straight to stage C",
    )
    parser.add_argument(
        "--for",
        dest="run_seconds",
        type=float,
        default=0.0,
        metavar="SECONDS",
        help="exit automatically after this many seconds (0 = run until Ctrl+C)",
    )
    parser.add_argument(
        "--diag",
        action="store_true",
        help="once bench stage C is reached, walk a fixed measurement sequence "
        "(duty/STBY/direction) with ~8 s between steps, printing what to measure",
    )
    parser.add_argument(
        "--auto-hb",
        dest="auto_hb_ms",
        type=float,
        default=0.0,
        metavar="MS",
        help="send the A-02 heartbeat 'k' every MS milliseconds while connected "
        "(0 = off; A-02 firmware revokes the output after 200 ms of silence)",
    )
    parser.add_argument(
        "--a02",
        action="store_true",
        help="single-wheel (A-02) helper: enable a 100 ms 'k' heartbeat and print the "
        "1..4 -> f/r -> +/- -> g key flow",
    )
    args = parser.parse_args()

    if args.list:
        print_ports()
        return 0

    port = args.port or find_ch340()
    if not port:
        print("CH340 not found. Available ports:")
        print_ports()
        print("plug the board in, or pass --port COMx explicitly")
        return 2

    try:
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = args.baud
        ser.bytesize = serial.EIGHTBITS
        ser.parity = serial.PARITY_NONE
        ser.stopbits = serial.STOPBITS_ONE
        ser.timeout = 0
        ser.write_timeout = 1
        ser.dsrdtr = False
        ser.rtscts = False
        ser.open()
        # On ALIENTEK boards CH340 DTR/RTS feed the one-key-download circuit.
        # Deassert both so a plain open never pulls the MCU into the bootloader.
        ser.dtr = False
        ser.rts = False
    except serial.SerialException as exc:
        print(f"cannot open {port}: {exc}")
        print("close any other program using it (Keil / XCOM / another console), then retry")
        return 2

    if not args.quiet_connect:
        print(f"connected {port} @ {args.baud} 8N1 (no newline is added to keys)")
        print("press the board RESET button, then type: m  -> q  -> + +  -> g  -> f / r  -> s")
        print("Ctrl+C to quit\n")

    if args.a02:
        print("[A02] key flow: 1/2/3/4 = LS_F/RS_F/LS_R/RS_R  ->  f or r  ->  + + (10%)  ->  g")
        print("[A02] 'k' heartbeat is sent automatically to feed the 200 ms watchdog; 's' stops")
        print("[A02] note: selecting a wheel or changing direction resets duty to 0%\n")

    if args.reset:
        ser.dtr = False
        time.sleep(0.05)
        ser.dtr = True
        time.sleep(0.15)
        ser.dtr = False
        print("[reset] DTR pulse sent (MCU restarts, banner should follow)")

    if args.send:
        ser.write(args.send.encode("ascii", "replace"))
        print(f"[sent] {args.send!r}")

    from msvcrt import getch, kbhit  # Windows console, no Enter needed

    buf = ""
    auto_bench_armed = bool(args.auto_bench)
    probe_skip_armed = bool(args.skip_probe)
    diag_armed = bool(args.diag)
    diag_active = False
    diag_index = 0
    diag_next = 0.0
    deadline = time.time() + args.run_seconds if args.run_seconds > 0 else None

    # A-02 heartbeat: the firmware revokes the output after 200 ms without any
    # valid character, so keep 'k' flowing while the operator drives the wheel.
    hb_period = args.auto_hb_ms / 1000.0
    if args.a02 and hb_period <= 0.0:
        hb_period = 0.1
    hb_next = 0.0
    hb_armed = False
    hb_announced = False
    # With an explicit --auto-hb the operator asked for it: start right away.
    # With --a02 alone, wait for the [A02] banner (or 2 s) so the boot prompt is
    # not disturbed by stray 'k' characters.
    hb_arm_at = time.time() if (args.auto_hb_ms > 0.0) else time.time() + 2.0
    if hb_period > 200.0:
        hb_period = 200.0
        print("[hb] clamped to 200 ms (A-02 timeout)")
    try:
        while True:
            if deadline is not None and time.time() >= deadline:
                break
            while kbhit():
                ch = getch()
                if ch in (b"\x03",):  # Ctrl+C
                    raise KeyboardInterrupt
                if ch in (b"\x00", b"\xe0"):  # function/arrow key prefix
                    getch()
                    continue
                ser.write(ch)
                shown = ch.decode("ascii", "replace")
                print(f"[tx] {shown!r}")
            if hb_period > 0.0:
                if (not hb_armed) and time.time() >= hb_arm_at:
                    hb_armed = True
                    hb_next = time.time()
                if hb_armed and time.time() >= hb_next:
                    ser.write(b"k")
                    hb_next = time.time() + hb_period
                    if not hb_announced:
                        hb_announced = True
                        print(f"[hb] sending 'k' every {hb_period * 1000:.0f} ms (200 ms watchdog)")
            if diag_active and diag_index < len(DIAG_STEPS) and time.time() >= diag_next:
                _, payload, title, expect = DIAG_STEPS[diag_index]
                ser.write(payload)
                print("\n" + "=" * 78)
                print(f"[DIAG] {title}")
                print(f"[DIAG] sent {payload.decode('ascii')!r}")
                for item in expect:
                    print(f"         {item}")
                print("=" * 78)
                diag_index += 1
                if diag_index < len(DIAG_STEPS):
                    diag_next = time.time() + DIAG_STEPS[diag_index][0] / 1000.0
                else:
                    diag_active = False
                    print(DIAG_VERDICT)
            data = ser.read(ser.in_waiting or 1)
            if data:
                buf += data.decode("utf-8", "replace")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.rstrip("\r")
                    print(line)
                    if auto_bench_armed and "press 'm'" in line:
                        ser.write(b"m")
                        auto_bench_armed = False
                        print("[tx] 'm'  (auto: entered MOTOR bench)")
                    if hb_period > 0.0 and (not hb_armed) and "[A02]" in line:
                        hb_armed = True
                        hb_next = time.time()
                    if probe_skip_armed and "PIN PROBE" in line:
                        ser.write(b"q")
                        probe_skip_armed = False
                        print("[tx] 'q'  (auto: skipped pin probe, stage C next)")
                    if diag_armed and "[C] SINGLE MOTOR" in line:
                        diag_armed = False
                        diag_active = True
                        diag_next = time.time() + DIAG_STEPS[0][0] / 1000.0
                        print("\n[DIAG] stage C reached - measurement walk starts in 1 s (~9 s per step)")
            else:
                time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            ser.close()
        except Exception:
            pass
        print("\nclosed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
