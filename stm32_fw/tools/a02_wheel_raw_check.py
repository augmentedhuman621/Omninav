"""Read each wheel's true forward polarity, one wheel at a time (A-02 v0.4).

For every wheel the firmware is told 'f' in RAW calibration mode, which drives that
motor's IN1 pin high - the purely electrical "forward" of the wiring, with the
mounting calibration bypassed. You then watch the wheel and note whether it rolls
towards the front of the car or towards the battery end. Four observations give the
k_calib_inv mask that makes all four wheels drive the car forward together.

Sequence per wheel: select wheel -> 'f' -> '+' x steps -> 'g' -> hold N s with a
'k' heartbeat -> 's' -> pause.

Examples:
    python a02_wheel_raw_check.py --duty 20 --hold 2
    python a02_wheel_raw_check.py --calib on --duty 20 --hold 2
"""

import argparse
import time

import serial

HB_PERIOD = 0.1

# Channel -> physical wheel: the channels are numbered by rotation group, so the
# two rear channels are crossed with respect to left/right on this X chassis.
WHEEL_NAMES = {1: "LS_F (front-left)", 2: "RS_F (front-right)",
               3: "LS_R (rear-right)", 4: "RS_R (rear-left)"}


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

    def stamp(self) -> str:
        return f"{time.time() - self.t0:6.2f}s"

    def write(self, payload: bytes, label: str = "") -> None:
        self.ser.write(payload)
        if label:
            print(f"[{self.stamp()}] [tx] {label}")

    def pump(self, seconds: float, heartbeat: bool = True) -> list[str]:
        end = time.time() + seconds
        out: list[str] = []
        next_hb = time.time()
        while time.time() < end:
            if heartbeat and time.time() >= next_hb:
                self.ser.write(b"k")
                next_hb = time.time() + HB_PERIOD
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
    ap.add_argument("--duty", type=int, default=20, help="percent 5..50 in 5 percent steps")
    ap.add_argument("--hold", type=float, default=2.0, help="seconds per wheel")
    ap.add_argument("--calib", choices=("raw", "on"), default="raw",
                    help="raw = bypass k_calib_inv ('f' means IN1 high), on = ship calibration")
    ap.add_argument("--wheels", default="1,2,3,4", help="wheel numbers to visit, e.g. 1 or 2,4")
    ap.add_argument("--pair", choices=("a", "b"), default=None,
                    help="drive one same-type pair as a unit instead: a = wheels 1+3, b = wheels 2+4")
    args = ap.parse_args()

    try:
        wheels = [int(w) for w in args.wheels.split(",") if w.strip()]
    except ValueError:
        print(f"!! bad --wheels '{args.wheels}'")
        return 2
    if not wheels or any(w not in (1, 2, 3, 4) for w in wheels):
        print(f"!! --wheels must list 1..4, got '{args.wheels}'")
        return 2

    steps = args.duty // 5
    if steps < 1 or steps > 10:
        print("!! --duty must be 5..50 in 5 percent steps")
        return 2

    bench = Bench(args.port)
    print(f"opened {args.port}  per-wheel  {args.calib} calibration  duty {args.duty}%  "
          f"hold {args.hold}s")

    bench.ser.dtr = False
    time.sleep(0.05)
    bench.ser.dtr = True
    time.sleep(0.15)
    bench.ser.dtr = False
    print(f"[{bench.stamp()}] DTR reset pulse")
    if not bench.wait_banner():
        print("!! A-02 banner not seen: flash the OMNINAV_APP_SINGLE_WHEEL=1 firmware first")
        bench.close()
        return 2

    # Let the application finish booting; keys sent too early are dropped by RX init
    bench.pump(0.8, heartbeat=False)

    want = "RAW" if args.calib == "raw" else "ON"
    calib_ok = False
    for attempt in range(1, 4):
        bench.write(b"p", f"p (status, try {attempt})")
        for line in bench.pump(0.4, heartbeat=False):
            if f"cal={want}" in line:
                calib_ok = True
        if calib_ok:
            break
        bench.write(b"d", f"d (toggle calibration, try {attempt})")
        bench.pump(0.3, heartbeat=False)
    if not calib_ok:
        print(f"!! could not reach cal={want}")
        bench.close()
        return 2
    print(f"[{bench.stamp()}] calibration confirmed {want}\n")

    if args.pair is not None:
        targets = [("PAIR-" + args.pair.upper(), "e" if args.pair == "a" else "t",
                    "ch 1+3 (front-left + rear-right, one diagonal)"
                    if args.pair == "a" else
                    "ch 2+4 (front-right + rear-left, the other diagonal)")]
    else:
        targets = [(f"wheel {w}/4", str(w), WHEEL_NAMES[w]) for w in wheels]

    for label, key, what in targets:
        print("=" * 62)
        print(f"=== {label}  {what}   {args.duty}%  {args.hold:.1f} s  (watch it now) ===")
        print("=" * 62)
        bench.write(key.encode(), f"{key} (select {what})")
        bench.pump(0.3, heartbeat=False)
        bench.write(b"f", "f (forward)")
        bench.pump(0.3, heartbeat=False)
        for step in range(1, steps + 1):
            bench.write(b"+", f"+ ({step * 5}%)")
            bench.pump(0.15, heartbeat=False)
        bench.write(b"g", "g (arm)")
        lines = bench.pump(args.hold)
        bench.write(b"s", "s (stop)")
        bench.pump(0.8, heartbeat=False)
        running = [line for line in lines if "state -> RUNNING" in line]
        if running:
            print(f"-> {label}: firmware says {running[0].split('RUNNING')[1].strip()}")
        else:
            print(f"-> {label}: !! RUNNING never reached")
        print()
        time.sleep(0.5)

    bench.close()
    print("=" * 62)
    print("Record for each wheel: did it roll towards the FRONT of the car")
    print("(the end away from the battery box) or towards the BATTERY end?")
    print("=" * 62)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
