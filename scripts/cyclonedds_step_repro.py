#!/usr/bin/env python3
"""After a wall-clock step back, do two ROS 2 processes still hear each other?

No HELIX code: a publisher (reliable, 50 Hz, depth 10) and a subscriber in two
processes; several such pairs at once, each in its own ROS domain. The clock is
stepped back once. Prints each pair's longest silence until 20 s after one step
size has passed, because that is when CycloneDDS loses its peers.

    cyclonedds_step_repro.py --out FILE [--real-clock]

--real-clock works only in the virtual machine of clock_step_vm.sh.
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

VM_MARKER = Path("/run/helix-clock-step-vm")
SHIM = Path(__file__).resolve().parent.parent / "src/helix_bringup/test/clock_step_shim.c"
STEP_AT = 5.0
PAIRS = 4
LEASE = ("<CycloneDDS><Domain><Discovery><LeaseDuration>{}s</LeaseDuration></Discovery>"
         "</Domain></CycloneDDS>")
CYCLONE, FAST = "rmw_cyclonedds_cpp", "rmw_fastrtps_cpp"
# (RMW, seconds back, CycloneDDS lease or None for its default of 10 s)
CONDITIONS = [(CYCLONE, s, None) for s in (0, 1, 2, 3, 5, 12, 30, 60)] + [
    (CYCLONE, 30, 60), (CYCLONE, 55, 60), (FAST, 30, None)]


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


def run(rmw, step, lease, real_clock, tmp):
    schedule = tmp / "schedule"
    schedule.write_bytes(bytes(4096))
    env = {**os.environ, "RMW_IMPLEMENTATION": rmw, "ROS_LOCALHOST_ONLY": "1",
           "CLOCK_STEPS_FILE": str(schedule)}
    env.pop("CYCLONEDDS_URI", None)
    if lease:
        env["CYCLONEDDS_URI"] = LEASE.format(lease)
    if not real_clock:
        env["LD_PRELOAD"] = str(tmp / "shim.so")
    end = STEP_AT + step + 20.0
    procs, files = [], []
    try:
        for pair in range(PAIRS):
            files.append((tmp / f"arrivals{pair}").open("w"))
            for role, out in (("subscribe", files[-1]), ("publish", subprocess.DEVNULL)):
                procs.append(subprocess.Popen(
                    [sys.executable, __file__, role], env={**env, "ROS_DOMAIN_ID": str(60 + pair)},
                    stdout=out, stderr=subprocess.DEVNULL))
        time.sleep(8.0)
        zero = time.monotonic()
        time.sleep(STEP_AT)
        if step and real_clock:
            time.clock_settime(
                time.CLOCK_REALTIME, time.time() - step)  # wall-ok: the clock being stepped
        elif step:
            words = (1, int(time.monotonic() * 1e9), int(-step * 1e9))
            schedule.write_bytes(b"".join(
                w.to_bytes(8, sys.byteorder, signed=True) for w in words) + bytes(4096))
        time.sleep(max(0.0, zero + end - time.monotonic()))
    finally:
        for p in procs:
            p.kill()
            p.wait()
        for f in files:
            f.close()
    silences = []
    for pair in range(PAIRS):
        times = [float(x) - zero for x in (tmp / f"arrivals{pair}").read_text().split()]
        points = [0.0, *(t for t in times if 0.0 < t < end), end]
        gap, at = max((b - a, a) for a, b in zip(points, points[1:]))
        silences.append({"longest_silence_s": round(gap, 2),
                         "seconds_after_step": round(at - STEP_AT, 1)})
    return silences


def main():
    if len(sys.argv) > 1 and sys.argv[1] in ("publish", "subscribe"):
        globals()[sys.argv[1]]()
        return
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--real-clock", action="store_true")
    parser.add_argument("--repeat", type=int, default=2)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    if args.real_clock and not VM_MARKER.exists():
        parser.error("--real-clock steps the system clock and only runs in clock_step_vm.sh")
    rows = []
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        if not args.real_clock:
            subprocess.run(["cc", "-shared", "-fPIC", "-o", str(tmp / "shim.so"), str(SHIM), "-ldl"],
                           check=True)
        for rmw, step, lease in CONDITIONS:
            pairs = [p for _ in range(args.repeat)
                     for p in run(rmw, step, lease, args.real_clock, tmp)]
            lost = sum(p["longest_silence_s"] > 1.0 for p in pairs)
            rows.append({"rmw": rmw, "step_back_s": step, "lease_s": lease or "default",
                         "pairs": len(pairs), "pairs_silent_over_1_s": lost, "each": pairs})
            print(rmw, "step", step, "lease", lease or "default", f"lost {lost} of {len(pairs)}",
                  [p["longest_silence_s"] for p in pairs], flush=True)
    Path(args.out).write_text(json.dumps({
        "kind": "software test without HELIX code; " + (
            "real clock_settime() steps in a virtual machine" if args.real_clock
            else "emulated wall-clock steps"), "conditions": rows}, indent=1) + "\n")


if __name__ == "__main__":
    main()
