#!/usr/bin/env python3
"""What a step of the wall clock does to HELIX's outputs, stage by stage.

Runs the six HELIX nodes that have timers and an observer, and steps their wall
clock 30 s every 2 s. Reports separately:

    publish pause   longest time between two zeros RECOVER published, from its
                    own log, and how much of it its thread waited for a CPU
    delivery gap    longest time between two zeros arriving at the observer,
                    and how long the observer's threads waited for a CPU then
    heartbeat gap   longest silence of any node's heartbeat
    port rebuilds   how often FastDDS replaced a shared-memory port (a new
                    inode behind /dev/shm/fastrtps_port*)

"plain timers" undoes HELIX's threads (steady rclpy timers only), to show what
they are for.

    clock_step_transport.py --out results/clock_step_transport.json

emulates the steps for these processes with clock_step_shim.c. --real-clock
steps the real system clock instead. It refuses to run outside the disposable
virtual machine that scripts/clock_step_vm.sh starts.
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
TEST = REPO / "src" / "helix_bringup" / "test"
SCENARIO = [sys.executable, str(TEST / "clock_step_scenario.py")]
VM_MARKER = Path("/run/helix-clock-step-vm")
NODES = ["RecoveryNode", "TopicRateMonitor", "PoseDriftMonitor", "JsonStateParser",
         "DiagnosisNode", "ContextBuffer"]
BEATS = [f"beat helix_{n}" for n in (
    "recovery_node", "topic_rate_monitor", "pose_drift_monitor", "json_state_parser",
    "diagnosis_node", "context_buffer")]
STEPS, DURATION, GAP = 15, 31.0, 0.12
DOMAIN = 78
PORTS = range(7400 + 250 * DOMAIN, 7650 + 250 * DOMAIN)  # other domains share /dev/shm
RMWS = ("rmw_fastrtps_cpp", "rmw_cyclonedds_cpp")
CONDITIONS = [(rmw, direction, timers) for rmw in RMWS for direction, timers in (
    ("none", "helix"), ("back", "helix"), ("forward", "helix"), ("back", "plain"))]


def watch_ports(rebuilds, stop):
    inodes = {}
    while not stop.is_set():
        for entry in os.scandir("/dev/shm"):
            number = entry.name[13:]
            if entry.name.startswith("fastrtps_port") and number.isdigit() and int(number) in PORTS:
                inode = entry.inode()
                if inodes.get(entry.name, inode) != inode:
                    rebuilds.append(time.monotonic())
                inodes[entry.name] = inode
        time.sleep(0.01)


def step_real_clock(schedule, stop):
    """Carry out the shim's schedule on the system clock of the virtual machine."""
    done, offset = 0, 0
    while not stop.is_set():
        raw = schedule.read_bytes()
        words = [int.from_bytes(raw[i:i + 8], sys.byteorder, signed=True)
                 for i in range(0, 8 * 33, 8)]
        if done < words[0] and time.monotonic_ns() >= words[1 + 2 * done]:
            target = words[2 + 2 * done]
            now = time.time_ns()  # wall-ok: the clock being stepped
            time.clock_settime_ns(time.CLOCK_REALTIME, now + target - offset)
            done, offset = done + 1, target
        time.sleep(0.001)
    now = time.time_ns()  # wall-ok: the clock being stepped
    time.clock_settime_ns(time.CLOCK_REALTIME, now - offset)


def gaps_between(times):
    points = [0.0, *(t for t in times if 0 <= t <= DURATION), DURATION]
    return [(b - a, a, b) for a, b in zip(points, points[1:])]


def cpu_wait_during(samples, begin, end):
    """Increase of a cumulative CPU wait over an interval, from (time, wait) samples."""
    before = [w for t, w in samples if t <= begin] or [samples[0][1]]
    after = [w for t, w in samples if t >= end] or [samples[-1][1]]
    return round(after[0] - before[-1], 3)


def run(rmw, direction, timers, real_clock, cpus, tmp):
    shim, schedule, trace = (tmp / n for n in ("shim.so", "schedule", "published"))
    schedule.write_bytes(bytes(4096))
    env = {**os.environ, "RMW_IMPLEMENTATION": rmw, "ROS_DOMAIN_ID": str(DOMAIN),
           "ROS_LOCALHOST_ONLY": "1", "CLOCK_STEPS_FILE": str(schedule),
           "CLOCK_STEP_TRACE": str(trace)}
    env.pop("CYCLONEDDS_URI", None)
    if timers == "plain":
        env["CLOCK_STEP_PLAIN_TIMERS"] = "1"
    if not real_clock:
        if not shim.exists():
            subprocess.run(["cc", "-shared", "-fPIC", "-o", str(shim),
                            str(TEST / "clock_step_shim.c"), "-ldl"], check=True)
        env["LD_PRELOAD"] = str(shim)
    sign = {"none": 0, "back": -1, "forward": 1}[direction]
    spec = {"schedule": str(schedule), "duration": DURATION, "ready": ["zero", *BEATS],
            "steps": [(1.0 + 2 * i, sign * 30.0 * (i + 1)) for i in range(STEPS)]}
    pin = ["taskset", "-c", cpus]
    rebuilds, stop = [], threading.Event()
    helpers = [threading.Thread(target=watch_ports, args=(rebuilds, stop))]
    if real_clock:
        helpers.append(threading.Thread(target=step_real_clock, args=(schedule, stop)))
    # The hint topic is moved so that nothing releases RECOVER's hold.
    nodes = [subprocess.Popen(
        [*pin, *SCENARIO, "node", n,
         *(["-r", "/helix/recovery_hints:=/clock_step/hints"] if n == NODES[0] else [])],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for n in NODES]
    for h in helpers:
        h.start()
    try:
        done = subprocess.run([*pin, *SCENARIO, "observe", json.dumps(spec)],
                              env=env, capture_output=True, text=True)
        crashed = [n for n, p in zip(NODES, nodes) if p.poll() is not None]
    finally:
        stop.set()
        for p in nodes:
            p.kill()
            p.wait()
        for h in helpers:
            h.join()
    if not done.stdout.strip():
        return {"failed": done.stderr.strip().splitlines()[-1:], "crashed": crashed}
    seen = json.loads(done.stdout.strip().splitlines()[-1])
    start = seen["start"]
    log = [tuple(map(float, line.split())) for line in trace.read_text().splitlines()]
    log = [(b - start, w) for b, _, w in log if 0 <= b - start <= DURATION]
    pause, p0, p1 = max(gaps_between([t for t, _ in log]))
    delivery = gaps_between(seen.get("zero", []))
    gap, g0, g1 = max(delivery)
    return {
        "publish_pause_s": round(pause, 3),
        "publisher_cpu_wait_in_it_s": cpu_wait_during(log, p0, p1),
        "delivery_gap_s": round(gap, 3),
        "publisher_cpu_wait_in_gap_s": cpu_wait_during(log, g0, g1),
        "observer_cpu_wait_in_gap_s": cpu_wait_during(seen["observer cpu wait"], g0, g1),
        f"delivery_gaps_over_{GAP}_s": sorted(
            (round(g, 3) for g, _, _ in delivery if g > GAP), reverse=True),
        "heartbeat_gap_s": round(max(
            max(gaps_between(seen.get(b, [])))[0] for b in BEATS), 3),
        "port_rebuilds": sum(t >= start for t in rebuilds),
        "crashed": crashed}


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--cpus", default="3,4")
    parser.add_argument("--real-clock", action="store_true")
    parser.add_argument("--code", help="commit to record (default: this checkout's)")
    args = parser.parse_args()
    if args.real_clock and not VM_MARKER.exists():
        parser.error("--real-clock steps the system clock and only runs in clock_step_vm.sh")
    results = []
    hogs = [subprocess.Popen(["taskset", "-c", c, sys.executable, "-c", "while True: pass"])
            for c in args.cpus.split(",")[:2]]
    try:
        with tempfile.TemporaryDirectory() as tmp:
            for rmw, direction, timers in CONDITIONS:
                runs = [run(rmw, direction, timers, args.real_clock, args.cpus, Path(tmp))
                        for _ in range(args.repeat)]
                results.append({"rmw": rmw, "steps": direction, "timers": timers,
                                "steps_per_run": STEPS if direction != "none" else 0, "runs": runs})
                print(rmw, direction, timers, [tuple(r.values()) for r in runs], flush=True)
    finally:
        for h in hogs:
            h.kill()
    code = args.code or subprocess.run(
        ["git", "rev-parse", "--short", "HEAD"], cwd=REPO, capture_output=True, text=True
    ).stdout.strip() + " or its child commit"
    Path(args.out).write_text(json.dumps({
        "kind": "software test, no robot; " + (
            "real clock_settime() steps in a virtual machine" if args.real_clock
            else "emulated wall-clock steps"),
        "command": "scripts/clock_step_vm.sh results/clock_step_transport_vm.json"
        if args.real_clock else
        "python3 scripts/clock_step_transport.py --out results/clock_step_transport.json",
        "code": code, "load": "2 CPUs shared with 2 busy loops",
        "step_s": 30, "conditions": results}, indent=1) + "\n")


if __name__ == "__main__":
    main()
