"""Open-loop plant curve for the A-02 bench: steady wheel speed vs duty.

Drives all four wheels forward (straight mode) at 10..45% duty, waits for the
start-up transient to pass and measures the steady-state counts/s of each wheel.
Prints the mm/s per wheel and the fitted mm/s per 1% duty, which is the number the
closed-loop feed-forward needs.

    D:\\python\\python.exe v023_plant.py --port COM6 --duties 10,15,20,25,30,35,40,45
"""

from __future__ import annotations

import argparse
import re
import sys
import time

import serial

ENC_RE = re.compile(r"enc LS_F=(-?\d+) RS_F=(-?\d+) LS_R=(-?\d+) RS_R=(-?\d+)")
NAMES = ("LS_F", "RS_F", "LS_R", "RS_R")
COUNTS_PER_MM = 10505.0 / 1000.0


class Bench:
    def __init__(self, port: str) -> None:
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = 115200
        self.ser.timeout = 0
        self.ser.write_timeout = 1
        self.ser.dsrdtr = False
        self.ser.rtscts = False
        self.ser.open()
        self.ser.dtr = False
        self.ser.rts = False
        self.t0 = time.time()
        self.buf = ""
        self.last = [0, 0, 0, 0]

    def write(self, payload: bytes) -> None:
        self.ser.write(payload)

    def pump(self, seconds: float, heartbeat: bool = True) -> None:
        end = time.time() + seconds
        next_hb = time.time()
        while time.time() < end:
            if heartbeat and time.time() >= next_hb:
                self.ser.write(b"k")
                next_hb = time.time() + 0.1
            data = self.ser.read(self.ser.in_waiting or 1)
            if not data:
                continue
            self.buf += data.decode("utf-8", "replace")
            while "\n" in self.buf:
                line, self.buf = self.buf.split("\n", 1)
                m = ENC_RE.search(line)
                if m:
                    self.last = [int(v) for v in m.groups()]

    def sample(self) -> list[int]:
        self.write(b"i")
        before = list(self.last)
        deadline = time.time() + 2.0
        while time.time() < deadline:
            self.pump(0.08, heartbeat=False)
            if self.last != before:
                return list(self.last)
        return list(self.last)

    def wait_banner(self, timeout: float = 8.0) -> bool:
        end = time.time() + timeout
        seen = ""
        while time.time() < end:
            data = self.ser.read(self.ser.in_waiting or 1)
            if not data:
                continue
            seen += data.decode("utf-8", "replace")
            if "app=single_wheel" in seen:
                return True
        return False

    def close(self) -> None:
        self.ser.close()


def run_duty(b: Bench, duty: int, hold: float) -> dict[int, float]:
    b.pump(0.2, heartbeat=False)
    b.write(b"a")
    b.pump(0.2, heartbeat=False)
    b.write(b"f")
    b.pump(0.2, heartbeat=False)
    b.write(b"y")
    b.pump(0.3, heartbeat=False)

    # duty steps: 5% each, from 0
    steps = duty // 5
    for _ in range(steps):
        b.write(b"+")
        b.pump(0.06, heartbeat=False)

    b.write(b"g")
    b.pump(hold * 0.5)                       # let the transient pass

    c0 = b.sample()
    t0 = time.time()
    b.pump(hold * 0.5)
    c1 = b.sample()
    span = time.time() - t0

    b.write(b"s")
    b.pump(0.4, heartbeat=False)

    speeds = []
    for i in range(4):
        speeds.append((c1[i] - c0[i]) / span / COUNTS_PER_MM)
    return {NAMES[i]: speeds[i] for i in range(4)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--duties", default="10,15,20,25,30,35,40,45")
    ap.add_argument("--hold", type=float, default=1.6)
    args = ap.parse_args()

    duties = [int(d) for d in args.duties.split(",")]
    b = Bench(args.port)
    rows = []
    try:
        b.ser.dtr = True
        time.sleep(0.15)
        b.ser.dtr = False
        time.sleep(0.15)
        if not b.wait_banner():
            print("!! no banner")
            return 1
        b.pump(0.8, heartbeat=False)
        print("duty%   LS_F     RS_F     LS_R     RS_R    mean(mm/s)")
        for duty in duties:
            s = run_duty(b, duty, args.hold)
            mean = sum(s.values()) / 4.0
            print(f"{duty:5d} {s['LS_F']:7.1f} {s['RS_F']:7.1f} {s['LS_R']:7.1f} {s['RS_R']:7.1f} {mean:10.1f}")
            rows.append((duty, mean))
    finally:
        b.close()

    # least squares fit mean = a * duty + b0
    n = len(rows)
    sx = sum(d for d, _ in rows)
    sy = sum(m for _, m in rows)
    sxx = sum(d * d for d, _ in rows)
    sxy = sum(d * m for d, m in rows)
    den = n * sxx - sx * sx
    if den:
        a = (n * sxy - sx * sy) / den
        b0 = (sy - a * sx) / n
        print()
        print(f"fit: speed = {a:.2f} mm/s per 1% duty + {b0:.1f} mm/s")
        print(f"feed-forward constant: {256.0 / a:.1f} Q8-units of duty-% per mm/s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
