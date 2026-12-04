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
    deadline = time.time() + args.run_seconds if args.run_seconds > 0 else None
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
                    if probe_skip_armed and "PIN PROBE" in line:
                        ser.write(b"q")
                        probe_skip_armed = False
                        print("[tx] 'q'  (auto: skipped pin probe, stage C next)")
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
