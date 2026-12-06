"""A-02 four-wheel walk (run AFTER flashing OMNINAV_APP_SINGLE_WHEEL=1).

For each wheel 1..4 = LS_F(front-left), RS_F(front-right), LS_R(rear-right),
RS_R(rear-left) -- the channels are numbered by rotation group, so the two rear
channels are crossed with respect to left/right on this X chassis:
    select wheel -> 'f' (FWD) -> '++' (duty 10%) -> 'g' (arm) -> hold 2.5 s -> 's'
A 'k' heartbeat is written every 100 ms in the same loop, because the A-02
firmware revokes the output when no valid character arrives within 200 ms.

The script only inspects the firmware side (state -> RUNNING, status lines).
Whether the wheel physically turns is for the operator to watch: the wheel under
test should be off the ground.
"""

import sys
import time

import serial

PORT = "COM6"
WHEELS = [(b"1", "LS_F front-left"), (b"2", "RS_F front-right"), (b"3", "LS_R rear-right"), (b"4", "RS_R rear-left")]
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
        self.lines: list[str] = []

    def stamp(self) -> str:
        return f"{time.time() - self.t0:6.2f}s"

    def write(self, payload: bytes, label: str = "") -> None:
        self.ser.write(payload)
        if label:
            print(f"[{self.stamp()}] [tx] {label}")

    def pump(self, seconds: float, heartbeat: bool = True, label: str = "") -> list[str]:
        """Read for `seconds`, writing 'k' every HB_PERIOD ms."""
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
                self.lines.append(line)
                print(f"[{self.stamp()}] {label}{line}")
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
    bench = Bench(PORT)
    print(f"opened {PORT}")

    bench.ser.dtr = False
    time.sleep(0.05)
    bench.ser.dtr = True
    time.sleep(0.15)
    bench.ser.dtr = False
    print(f"[{bench.stamp()}] DTR reset pulse")

    if not bench.wait_banner():
        print("!! A-02 banner not seen: is the A-02 firmware flashed (OMNINAV_APP_SINGLE_WHEEL=1)?")
        bench.close()
        return 2
    print(f"[{bench.stamp()}] A-02 banner OK, starting four-wheel walk\n")

    results: dict[str, bool] = {}
    for key, name in WHEELS:
        print("=" * 70)
        print(f"WHEEL {key.decode()}  {name}")
        print("=" * 70)
        bench.write(key, f"{key.decode()} (select {name})")
        bench.pump(0.4, heartbeat=True, label="  ")
        bench.write(b"f", "f (FWD, duty reset to 0)")
        bench.pump(0.4, heartbeat=True, label="  ")
        # one '+' per 150 ms: the firmware consumes one character per loop tick,
        # and two bytes in the same URB occasionally collapse into one
        for step in range(1, 4):
            bench.write(b"+", f"+ ({step * 5}%)")
            bench.pump(0.15, heartbeat=True, label="  ")
        bench.write(b"g", "g (arm -> RUNNING on next 20 ms tick)")
        lines = bench.pump(3.0, heartbeat=True, label="  ")
        bench.write(b"s", "s (stop)")
        bench.pump(0.6, heartbeat=True, label="  ")
        running = any("state -> RUNNING" in line for line in lines)
        results[name] = running
        print(f"  -> {'RUNNING reached' if running else '!! RUNNING never reached'}\n")

    bench.close()
    print("=" * 70)
    print("SUMMARY (watch the wheels; this table is the firmware side only)")
    for key, name in WHEELS:
        state = "RUNNING ok" if results.get(name) else "FAILED"
        print(f"  {key.decode()} {name:18s} {state}")
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
