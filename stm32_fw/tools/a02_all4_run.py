"""Drive all four wheels together (A-02 v0.2 firmware) for a timed straight run.

Sequence: optional per-wheel direction inverts -> 'a' (all four) -> 'f'/'r' ->
duty steps -> 'g' -> hold N seconds with a 'k' heartbeat every 100 ms -> 's'.

The firmware revokes the output within 200 ms without a heartbeat, so the run
stops by itself even if this script dies.

Examples:
    python a02_all4_run.py --duty 30 --hold 15
    python a02_all4_run.py --duty 25 --hold 5 --invert 2,4
"""

import argparse
import time

import serial

HB_PERIOD = 0.1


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
    ap.add_argument("--duty", type=int, default=30, help="percent 5..50 in 5 percent steps")
    ap.add_argument("--hold", type=float, default=15.0, help="seconds to drive")
    ap.add_argument("--dir", choices=("fwd", "rev"), default="fwd")
    ap.add_argument("--invert", default="", help="wheel numbers to flip, e.g. 2,4 (1..4)")
    args = ap.parse_args()

    steps = args.duty // 5
    if steps < 1 or steps > 10:
        print("!! --duty must be 5..50 in 5 percent steps")
        return 2

    bench = Bench(args.port)
    print(f"opened {args.port}  all-four  {args.dir}  duty {args.duty}%  hold {args.hold}s")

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
    print()

    wheels = [w.strip() for w in args.invert.split(",") if w.strip()]
    if wheels:
        for w in wheels:
            if w not in ("1", "2", "3", "4"):
                print(f"!! bad wheel '{w}' in --invert (1..4)")
                bench.close()
                return 2
            key = str(int(w) + 4).encode()  # 1..4 -> 5..8 toggles invert
            bench.write(key, f"{key.decode()} (invert wheel {w})")
            bench.pump(0.3)

    bench.write(b"a", "a (target ALL FOUR wheels)")
    bench.pump(0.4)
    bench.write(b"f" if args.dir == "fwd" else b"r", f"{'f' if args.dir == 'fwd' else 'r'} ({args.dir})")
    bench.pump(0.4)
    for step in range(1, steps + 1):
        bench.write(b"+", f"+ ({step * 5}%)")
        bench.pump(0.15)
    bench.write(b"g", "g (arm)")
    print(f">>> driving all four wheels for {args.hold:.1f} s now")
    lines = bench.pump(args.hold)
    bench.write(b"s", "s (stop)")
    bench.pump(0.6)
    bench.close()

    running = [line for line in lines if "state -> RUNNING" in line]
    if running:
        print(f"-> firmware side: {running[0]}")
        return 0
    print("-> firmware side: !! RUNNING never reached")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
