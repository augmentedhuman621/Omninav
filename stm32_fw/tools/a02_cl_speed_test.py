"""Closed-loop speed tracking test for the A-02 v0.20 firmware.

For every target speed (mm/s) this script:
  * arms the board ('g') and selects all four wheels in straight mode ('a' 'f'),
  * sends 'v<target>' + Enter (closed-loop target),
  * keeps the heartbeat going for --hold seconds while sampling the four counters,
  * computes the measured speed of each wheel in mm/s (10505 counts/m),
  * prints target vs measured and the tracking error.

Run with the wheels off the ground.

    D:\\python\\python.exe v020_cl_test.py --port COM6 --speeds 100,200,300
"""

from __future__ import annotations

import argparse
import re
import sys
import time

import serial

ENC_RE = re.compile(r"enc LS_F=(-?\d+) RS_F=(-?\d+) LS_R=(-?\d+) RS_R=(-?\d+)")
CL_RE = re.compile(r"cl target=(-?\d+) mm/s \((\d+) counts/20 ms\) duty=(-?\d+)%/(-?\d+)%/(-?\d+)%/(-?\d+)%")
NAMES = ("LS_F", "RS_F", "LS_R", "RS_R")
COUNTS_PER_MM = 10505.0 / 1000.0        # 10.505 counts per mm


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
        self.cl = None

    def stamp(self) -> str:
        return f"{time.time() - self.t0:6.2f}s"

    def write(self, payload: bytes, label: str) -> None:
        self.ser.write(payload)
        print(f"[{self.stamp()}] [tx] {label}")

    def pump(self, seconds: float, heartbeat: bool = True, quiet: bool = False) -> None:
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
                line = line.rstrip("\r")
                if not line.strip():
                    continue
                if not quiet:
                    print(f"[{self.stamp()}] {line}")
                m = ENC_RE.search(line)
                if m:
                    self.last = [int(v) for v in m.groups()]
                m = CL_RE.search(line)
                if m:
                    self.cl = (int(m.group(1)), tuple(int(m.group(i)) for i in (3, 4, 5, 6)))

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
                if "app=single_wheel" in line:
                    print(f"[{self.stamp()}] {line.strip()}")
            if "app=single_wheel" in seen:
                return True
        return False

    def send_paced(self, payload: bytes, gap: float = 0.05) -> None:
        """Send byte by byte: a burst can overrun the polled USART1 RX and lose
        characters (the digits of a 'v' entry are the ones that suffer)."""
        for i in range(len(payload)):
            self.ser.write(payload[i:i + 1])
            self.pump(gap, heartbeat=False, quiet=True)

    def sample(self) -> list[int]:
        self.write(b"i", "'i' read counters")
        deadline = time.time() + 2.0
        before = list(self.last)
        while time.time() < deadline:
            self.pump(0.1, quiet=True)
            if self.last != before:
                return list(self.last)
        return list(self.last)

    def close(self) -> None:
        self.ser.close()


def run_speed(b: Bench, speed: int, hold: float) -> None:
    print()
    print(f"===== target {speed} mm/s =====")
    b.write(b"a", "'a' all four wheels")
    b.pump(0.25, heartbeat=False, quiet=True)
    b.write(b"f", "'f' straight forward")
    b.pump(0.25, heartbeat=False, quiet=True)
    b.write(b"y", "'y' zero counters")
    b.pump(0.3, heartbeat=False, quiet=True)
    b.write(b"g", "'g' arm")
    b.pump(0.3, heartbeat=False, quiet=True)
    b.send_paced(b"v" + str(speed).encode() + b"\r")
    print(f"[{b.stamp()}] [tx] 'v{speed}' closed loop (paced)")

    c0 = None
    t0 = None
    samples: list[tuple[float, list[int]]] = []
    end = time.time() + hold
    while time.time() < end:
        c = b.sample()
        if c0 is None:
            c0, t0 = c, time.time()
        else:
            samples.append((time.time() - t0, [v - w for v, w in zip(c, c0)]))
        b.pump(0.4, quiet=True)

    b.write(b"s", "'s' stop")
    b.pump(0.5, heartbeat=False, quiet=True)

    if not samples or t0 is None:
        print("  !! no samples")
        return

    # steady state = slope across the last two samples (the first second is the
    # start-up transient and must not be folded into the average)
    (t_a, c_a), (t_b, c_b) = samples[-2], samples[-1]
    span = t_b - t_a
    print(f"  steady window: {span:.2f} s (t={t_a:.2f}..{t_b:.2f})")

    # peak deviation over the transient samples, for the step response note
    devs = []
    for st, sc in samples:
        if st <= 0:
            continue
        devs.append(max(abs(sc[i] / st / COUNTS_PER_MM - speed) / speed * 100.0 for i in range(4)))

    print("  wheel   target      measured      error")
    ok = True
    for i, name in enumerate(NAMES):
        measured = (c_b[i] - c_a[i]) / span / COUNTS_PER_MM
        err = (measured - speed) / speed * 100.0
        print(f"  {name}   {speed:6d}   {measured:9.1f}   {err:+7.1f}%")
        if abs(err) > 10.0:
            ok = False
    if b.cl is not None:
        print(f"  firmware: target={b.cl[0]} mm/s duty={b.cl[1]}")
    print(f"  tracking: {'OK' if ok else 'OUT OF 15%'}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--speeds", default="100,200,300")
    ap.add_argument("--hold", type=float, default=3.0)
    args = ap.parse_args()

    speeds = [int(s) for s in args.speeds.split(",") if s.strip()]

    b = Bench(args.port)
    try:
        b.ser.dtr = True
        time.sleep(0.15)
        b.ser.dtr = False
        time.sleep(0.15)
        if not b.wait_banner():
            print("!! no banner")
            return 1
        b.pump(0.8, heartbeat=False, quiet=True)
        for speed in speeds:
            run_speed(b, speed, args.hold)
    finally:
        b.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
