#!/usr/bin/env python3
"""After a wall-clock step back, does a reliable topic recover from a lost message?

No HELIX code: one rclpy publisher (reliable, 50 Hz, depth 10) and one
subscriber in two processes. The subscriber's process is stopped for 0.3 s every
2 s, so that it misses messages and has to ask for them again. The clock is
stepped 30 s back at 5 s, or not at all. Prints the longest silence at the
subscriber in 45 s.

    cyclonedds_step_repro.py [--real-clock]    # the latter only in clock_step_vm.sh
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

VM_MARKER = Path("/run/helix-clock-step-vm")
SHIM = Path(__file__).resolve().parent.parent / "src/helix_bringup/test/clock_step_shim.c"
STEP_AT, STEP, END = 5.0, -30.0, 45.0


def publish():
    import rclpy
    from nav_msgs.msg import Odometry
    rclpy.init()
    pub = rclpy.create_node("repro_pub").create_publisher(Odometry, "/repro", 10)
    while True:
        pub.publish(Odometry())
        time.sleep(0.02)


def subscribe():
    import rclpy
    from nav_msgs.msg import Odometry
    rclpy.init()
    node = rclpy.create_node("repro_sub")
    node.create_subscription(Odometry, "/repro", lambda _: print(time.monotonic(), flush=True), 10)
    rclpy.spin(node)


def run(rmw, step, stall, real_clock, tmp):
    schedule = tmp / "schedule"
    schedule.write_bytes(bytes(4096))
    env = {**os.environ, "RMW_IMPLEMENTATION": rmw, "ROS_LOCALHOST_ONLY": "1",
           "CLOCK_STEPS_FILE": str(schedule)}
    if not real_clock:
        env["LD_PRELOAD"] = str(tmp / "shim.so")
    with (tmp / "arrivals").open("w") as out:
        sub, pub = (subprocess.Popen([sys.executable, __file__, role], env=env, stdout=o,
                                     stderr=subprocess.DEVNULL)
                    for role, o in (("subscribe", out), ("publish", subprocess.DEVNULL)))
        try:
            time.sleep(4.0)
            zero = time.monotonic()
            events = [(STEP_AT, "step")] if step else []
            if stall:
                events += [(t, "stall") for t in range(1, int(END) - 1, 2)]
            for at, what in sorted(events):
                time.sleep(max(0.0, zero + at - time.monotonic()))
                if what == "stall":
                    sub.send_signal(signal.SIGSTOP)
                    time.sleep(0.3)
                    sub.send_signal(signal.SIGCONT)
                elif real_clock:
                    time.clock_settime(
                        time.CLOCK_REALTIME, time.time() + STEP)  # wall-ok: the clock stepped
                else:
                    words = (1, int(time.monotonic() * 1e9), int(STEP * 1e9))
                    schedule.write_bytes(b"".join(
                        w.to_bytes(8, sys.byteorder, signed=True) for w in words) + bytes(4096))
            time.sleep(max(0.0, zero + END - time.monotonic()))
        finally:
            sub.kill()
            pub.kill()
            sub.wait()
            pub.wait()
    times = [float(x) - zero for x in (tmp / "arrivals").read_text().split()]
    points = [0.0, *(t for t in times if 0.0 < t < END), END]
    gap, at = max((b - a, a) for a, b in zip(points, points[1:]))
    return {"rmw": rmw, "step_back": step, "stalls": stall, "longest_silence_s": round(gap, 2),
            "from_s": round(at, 2)}


def main():
    if len(sys.argv) > 1 and sys.argv[1] in ("publish", "subscribe"):
        globals()[sys.argv[1]]()
        return
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--real-clock", action="store_true")
    parser.add_argument("--repeat", type=int, default=2)
    parser.add_argument("--out")
    args = parser.parse_args()
    if args.real_clock and not VM_MARKER.exists():
        parser.error("--real-clock steps the system clock and only runs in clock_step_vm.sh")
    rows = []
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        if not args.real_clock:
            subprocess.run(["cc", "-shared", "-fPIC", "-o", str(tmp / "shim.so"), str(SHIM), "-ldl"],
                           check=True)
        for rmw in ("rmw_cyclonedds_cpp", "rmw_fastrtps_cpp"):
            for step, stall in ((True, True), (False, True), (True, False)):
                for _ in range(args.repeat):
                    rows.append(run(rmw, step, stall, args.real_clock, tmp))
                    print(rows[-1], flush=True)
    if args.out:
        Path(args.out).write_text(json.dumps({
            "kind": "software test without HELIX code; " + (
                "real clock_settime() step in a virtual machine" if args.real_clock
                else "emulated wall-clock step"), "runs": rows}, indent=1) + "\n")


if __name__ == "__main__":
    main()
