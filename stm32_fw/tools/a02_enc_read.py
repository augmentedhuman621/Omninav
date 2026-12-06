#!/usr/bin/env python3
"""A-02 (v0.8+) encoder readout over the USART1 debug console.

What it does:
    DTR reset -> wait for the A-02 banner -> quiet 0.8 s (the RX init eats keys
    sent too early) -> 'y' zero the counters -> 'o' switch on the 500 ms periodic
    counter print -> capture for N seconds -> 'o' off -> 's' stop.
    Every firmware line is echoed, then a per-wheel summary is printed:
    first/last counter value, signed delta and the peak delta between two prints.

How the counters are meant to be used:
    1) hand-turn exactly one wheel one full revolution and watch which counter
       moves: that proves the "timer -> physical wheel" map;
    2) a full turn of a 60:1 geared wheel should read about 2640 counts
       (11 lines x 4 edges x 60), see the encoder wiring delivery note, section 7;
    3) push the whole car 0.5 m forward: all four deltas must have the same sign.
       A reversed one is fixed in firmware (count = -count), never by rewiring.

Examples:
    python a02_enc_read.py --seconds 10
    python a02_enc_read.py --port COM6 --seconds 20 --no-zero
"""

from __future__ import annotations

import argparse
import re
import time

import serial

BAUD = 115200
QUIET_AFTER_BANNER = 0.8

ENC_RE = re.compile(
    r"enc LS_F=(-?\d+)\s+RS_F=(-?\d+)\s+LS_R=(-?\d+)\s+RS_R=(-?\d+)"
)
# Channel labels as printed by the firmware. The channels are numbered by rotation
# group, so on this X chassis LS_R is the REAR-RIGHT wheel and RS_R the REAR-LEFT one.
WHEELS = ("LS_F", "RS_F", "LS_R", "RS_R")


class Bench:
    def __init__(self, port: str) -> None:
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = BAUD
        self.ser.timeout = 0
        self.ser.write_timeout = 1
        self.ser.dsrdtr = False
        self.ser.rtscts = False
        self.ser.open()
        self.ser.dtr = False
        self.ser.rts = False
        self.t0 = time.time()
        self.buf = ""

    def stamp(self) -> str:
        return f"{time.time() - self.t0:6.2f}s"

    def reset(self) -> None:
        self.ser.dtr = False
        time.sleep(0.05)
        self.ser.dtr = True
        time.sleep(0.15)
        self.ser.dtr = False
        print(f"[{self.stamp()}] DTR reset pulse")

    def pump(self, seconds: float, echo: bool = True) -> list[str]:
        end = time.time() + seconds
        out: list[str] = []
        while time.time() < end:
            data = self.ser.read(self.ser.in_waiting or 1)
            if not data:
                continue
            self.buf += data.decode("utf-8", "replace")
            while "\n" in self.buf:
                line, self.buf = self.buf.split("\n", 1)
                line = line.rstrip("\r")
                if not line.strip():
                    continue
                out.append(line)
                if echo:
                    print(f"[{self.stamp()}] {line}")
        return out

    def wait_banner(self, timeout: float = 8.0) -> bool:
        end = time.time() + timeout
        seen = ""
        while time.time() < end:
            data = self.ser.read(self.ser.in_waiting or 1)
            if not data:
                continue
            text = data.decode("utf-8", "replace")
            seen += text
            for line in text.replace("\r", "").split("\n"):
                if line.strip():
                    print(f"[{self.stamp()}] {line}")
            if "app=single_wheel" in seen:
                return True
        return False

    def close(self) -> None:
        self.ser.close()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--seconds", type=float, default=10.0, help="capture window")
    ap.add_argument("--no-zero", action="store_true", help="keep the running counters")
    args = ap.parse_args()

    bench = Bench(args.port)
    print(f"opened {args.port}  capture {args.seconds}s  zero={'no' if args.no_zero else 'yes'}")
    bench.reset()
    if not bench.wait_banner():
        print("!! A-02 banner not seen: flash the OMNINAV_APP_SINGLE_WHEEL=1 firmware first")
        bench.close()
        return 2

    # The banner is printed before the command loop starts; keys sent too early are
    # dropped by the RX init, hence the quiet window.
    bench.pump(QUIET_AFTER_BANNER, echo=False)

    if not args.no_zero:
        bench.ser.write(b"y")
    bench.ser.write(b"o")   # periodic print on

    lines = bench.pump(args.seconds)

    bench.ser.write(b"o")   # periodic print off
    bench.ser.write(b"s")

    samples: list[tuple[int, int, int, int]] = []
    for line in lines:
        m = ENC_RE.search(line)
        if m:
            samples.append(tuple(int(g) for g in m.groups()))  # type: ignore[arg-type]

    print()
    if not samples:
        print("!! no 'enc ...' line captured: is the firmware v0.8 or newer, and did 'o' arrive?")
        bench.close()
        return 1

    print(f"captured {len(samples)} encoder prints")
    print(f"{'wheel':6s} {'first':>8s} {'last':>8s} {'delta':>8s} {'peak/print':>10s}")
    for i, name in enumerate(WHEELS):
        col = [s[i] for s in samples]
        d = [col[k + 1] - col[k] for k in range(len(col) - 1)]
        peak = max(d, key=abs) if d else 0
        print(f"{name:6s} {col[0]:8d} {col[-1]:8d} {col[-1] - col[0]:8d} {peak:10d}")
    print()
    print("Reading: one hand-turned revolution of a wheel should be ~2640 counts (11 lines x 4 edges x 60 gear ratio);")
    print("         no wheel moving = encoder not connected or 3.3 V/GND not shared; only one moving = only that channel is wired.")
    bench.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
