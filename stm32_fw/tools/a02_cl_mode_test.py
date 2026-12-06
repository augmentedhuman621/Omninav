"""Closed-loop mode sweep + step response for the A-02 bench (firmware v0.23).

For every chassis mode (f/r/l/c/j/n) the script commands one speed and checks that
EVERY wheel holds the same magnitude - the loop works on magnitudes and lets the
mode pick each wheel's sign. Then --step records the start-up trajectory of one
mode so the overshoot / rise time can be read off.

    python v023_modes.py --port COM6 --speed 150
    python v023_modes.py --port COM6 --step-mode f --step-speed 150
"""

from __future__ import annotations

import argparse
import re
import sys
import time

import serial

ENC_RE = re.compile(r"enc LS_F=(-?\d+) RS_F=(-?\d+) LS_R=(-?\d+) RS_R=(-?\d+)")
CL_RE = re.compile(r"cl target=(-?\d+) mm/s duty=\((-?\d+), (-?\d+), (-?\d+), (-?\d+)\)")
NAMES = ("LS_F", "RS_F", "LS_R", "RS_R")
COUNTS_PER_MM = 10505.0 / 1000.0

MODES = {
    "f": "straight forward",
    "r": "straight reverse",
    "l": "spin left (CCW)",
    "c": "spin right (CW)",
    "j": "strafe left",
    "n": "strafe right",
}
EXPECT = {
    "f": (+1, +1, +1, +1),
    "r": (-1, -1, -1, -1),
    "l": (-1, +1, +1, -1),
    "c": (+1, -1, -1, +1),
}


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
        self.cl: tuple[int, tuple[int, int, int, int]] | None = None

    def stamp(self) -> str:
        return f"{time.time() - self.t0:6.2f}s"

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
                line = line.strip()
                m = ENC_RE.search(line)
                if m:
                    self.last = [int(v) for v in m.groups()]
                m = CL_RE.search(line)
                if m:
                    self.cl = (int(m.group(1)), tuple(int(m.group(k)) for k in range(2, 6)))

    def send_paced(self, payload: bytes, gap: float = 0.05) -> None:
        for i in range(len(payload)):
            self.ser.write(payload[i:i + 1])
            self.pump(gap, heartbeat=False)

    def sample(self) -> list[int]:
        before = list(self.last)
        self.ser.write(b"i")
        deadline = time.time() + 1.5
        while time.time() < deadline:
            self.pump(0.06, heartbeat=False)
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


def arm_mode(b: Bench, mode: str, speed: int) -> None:
    b.ser.write(b"a")
    b.pump(0.2, heartbeat=False)
    b.ser.write(mode.encode())
    b.pump(0.2, heartbeat=False)
    b.ser.write(b"y")
    b.pump(0.25, heartbeat=False)
    b.ser.write(b"g")
    b.pump(0.25, heartbeat=False)
    b.send_paced(b"v" + str(speed).encode() + b"\r")
    b.pump(0.2, heartbeat=False)


def measure(b: Bench, hold: float) -> dict[str, float]:
    b.pump(hold * 0.55)                       # let the transient settle
    c0 = b.sample()
    t0 = time.time()
    b.pump(hold * 0.45)
    c1 = b.sample()
    span = time.time() - t0
    return {NAMES[i]: (c1[i] - c0[i]) / span / COUNTS_PER_MM for i in range(4)}


def stop(b: Bench) -> None:
    b.ser.write(b"s")
    b.pump(0.5, heartbeat=False)


def run_mode(b: Bench, mode: str, speed: int, hold: float) -> bool:
    print()
    print(f"===== mode '{mode}' ({MODES[mode]}) target {speed} mm/s =====")
    arm_mode(b, mode, speed)
    if b.cl is not None:
        print(f"  firmware: target={b.cl[0]} mm/s duty={b.cl[1]}")
    got = measure(b, hold)
    stop(b)

    print("  wheel   target    measured     error    sign")
    ok = True
    for i, name in enumerate(NAMES):
        v = got[name]
        err = (abs(v) - speed) / speed * 100.0
        sign = "+" if v >= 0 else "-"
        exp = EXPECT.get(mode)
        if exp is None:
            note = ""
        else:
            note = "ok" if (sign == "+") == (exp[i] > 0) else "WRONG SIGN"
            if note:
                ok = ok and note == "ok"
        print(f"  {name}   {speed:6d}   {v:9.1f}   {err:+7.1f}%   {sign}  {note}")
        if abs(err) > 10.0:
            ok = False
    print(f"  result: {'OK' if ok else 'FAIL'}")
    return ok


def run_trace(b: Bench, mode: str, speed: int, duration: float) -> None:
    """Record the start-up transient from the board's periodic counter print.

    'o' makes the firmware print all four counters every APP_ENC_PRINT_MS, so the
    whole trace runs while the heartbeat keeps the output armed.
    """
    print()
    print(f"===== trace: mode '{mode}' 0 -> {speed} mm/s =====")
    b.ser.write(b"o")                          # periodic counter print ON
    b.pump(0.3, heartbeat=False)
    b.ser.write(b"a")
    b.pump(0.2, heartbeat=False)
    b.ser.write(mode.encode())
    b.pump(0.2, heartbeat=False)
    b.ser.write(b"o")                          # back off while zeroing
    b.pump(0.2, heartbeat=False)
    b.ser.write(b"y")
    b.pump(0.3, heartbeat=False)
    b.ser.write(b"g")
    b.pump(0.2, heartbeat=False)
    b.ser.write(b"o")                          # ON again for the trace
    b.pump(0.15, heartbeat=False)

    t0 = time.time()
    marks: list[tuple[float, list[int]]] = []
    b.send_paced(b"v" + str(speed).encode() + b"\r", gap=0.03)
    while time.time() - t0 < duration:
        n = len(marks)
        b.pump(0.03)
        while len(marks) > n:                  # pump() does not append; see below
            break
        marks.append((time.time() - t0, list(b.last)))
    stop(b)
    b.ser.write(b"o")
    b.pump(0.2, heartbeat=False)

    # dedupe consecutive samples whose counters did not advance
    clean: list[tuple[float, list[int]]] = []
    for t, c in marks:
        if clean and c == clean[-1][1]:
            continue
        clean.append((t, c))

    print("    t[s]   win    LS_F    RS_F    LS_R    RS_R")
    peak = 0.0
    for k in range(1, len(clean)):
        t_a, c_a = clean[k - 1]
        t_b, c_b = clean[k]
        dt = t_b - t_a
        if dt <= 0:
            continue
        sp = [(c_b[i] - c_a[i]) / dt / COUNTS_PER_MM for i in range(4)]
        peak = max(peak, max(abs(v) for v in sp))
        print(f"  {t_b:6.2f} {dt:5.2f} " + " ".join(f"{v:7.1f}" for v in sp))
    print(f"  peak window speed {peak:.1f} mm/s = {peak / speed * 100.0:.0f}% of target")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--speed", type=int, default=150)
    ap.add_argument("--hold", type=float, default=2.6)
    ap.add_argument("--modes", default="f,r,l,c,j,n")
    ap.add_argument("--step-mode", default="")
    ap.add_argument("--step-speed", type=int, default=150)
    ap.add_argument("--step-duration", type=float, default=3.0)
    args = ap.parse_args()

    b = Bench(args.port)
    results = {}
    try:
        b.ser.dtr = True
        time.sleep(0.15)
        b.ser.dtr = False
        time.sleep(0.15)
        if not b.wait_banner():
            print("!! no banner")
            return 1
        b.pump(0.8, heartbeat=False)
        if args.step_mode:
            run_trace(b, args.step_mode, args.step_speed, args.step_duration)
        else:
            for mode in [m.strip() for m in args.modes.split(",") if m.strip()]:
                results[mode] = run_mode(b, mode, args.speed, args.hold)
            print()
            print("summary: " + "  ".join(f"{m}={'OK' if r else 'FAIL'}" for m, r in results.items()))
    finally:
        b.close()
    return 0 if (all(results.values()) if results else True) else 1


if __name__ == "__main__":
    sys.exit(main())
