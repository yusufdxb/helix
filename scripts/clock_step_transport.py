#!/usr/bin/env python3
"""Do RECOVER's zeros still arrive when the computer's wall clock is stepped?

Runs the six HELIX nodes that have timers and an observer, all on one emulated
wall clock (src/helix_bringup/test/clock_step_shim.c), and steps it 30 s every
2 s. Reports separately:

    publish pause   longest time between two publishes, from RECOVER's own log
    delivery gap    longest time between two arrivals at the observer
    port rebuilds   how often FastDDS replaced a shared-memory port (a new
                    inode behind /dev/shm/fastrtps_port*), and whether that
                    happened during the gaps

    clock_step_transport.py --out results/clock_step_transport.json

Software only. No clock is stepped outside these processes. "no shared memory"
runs in a private network namespace, because ROS_LOCALHOST_ONLY=1 would
override the transport profile. CPUs are shared with two busy loops.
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
NODES = ["RecoveryNode", "TopicRateMonitor", "PoseDriftMonitor", "JsonStateParser",
         "DiagnosisNode", "ContextBuffer"]
READY = ["zero", *(f"beat helix_{n}" for n in (
    "recovery_node", "topic_rate_monitor", "pose_drift_monitor", "json_state_parser",
    "diagnosis_node", "context_buffer"))]
STEPS, DURATION, GAP = 15, 31.0, 0.12
DOMAIN = 78
PORTS = range(7400 + 250 * DOMAIN, 7650 + 250 * DOMAIN)  # other domains share /dev/shm
CONDITIONS = [  # RMW, direction of the steps, shared memory
    ("rmw_fastrtps_cpp", "none", True), ("rmw_fastrtps_cpp", "back", True),
    ("rmw_fastrtps_cpp", "forward", True), ("rmw_fastrtps_cpp", "back", False),
    ("rmw_cyclonedds_cpp", "none", False), ("rmw_cyclonedds_cpp", "back", False),
    ("rmw_cyclonedds_cpp", "forward", False)]
UDP_PROFILE = """<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
<transport_descriptors><transport_descriptor><transport_id>udp</transport_id>
<type>UDPv4</type></transport_descriptor></transport_descriptors>
<participant profile_name="udp_only" is_default_profile="true"><rtps>
<userTransports><transport_id>udp</transport_id></userTransports>
<useBuiltinTransports>false</useBuiltinTransports></rtps></participant></profiles>
"""


def watch_ports(rebuilds, stop):
    inodes = {}
    while not stop.is_set():
        for entry in os.scandir("/dev/shm"):
            number = entry.name[13:]
            if entry.name.startswith("fastrtps_port") and number.isdigit() and int(number) in PORTS:
                inode = entry.inode()
                if inodes.get(entry.name, inode) != inode:
                    rebuilds.append((time.monotonic(), entry.name))
                inodes[entry.name] = inode
        time.sleep(0.01)


def run(rmw, direction, shared_memory, cpus, tmp):
    shim, schedule, trace, profile = (
        tmp / n for n in ("shim.so", "schedule", "published", "udp.xml"))
    if not shim.exists():
        subprocess.run(["cc", "-shared", "-fPIC", "-o", str(shim),
                        str(TEST / "clock_step_shim.c"), "-ldl"], check=True)
    schedule.write_bytes(bytes(4096))
    pin, isolate = ["taskset", "-c", cpus], []
    env = {**os.environ, "RMW_IMPLEMENTATION": rmw, "ROS_DOMAIN_ID": str(DOMAIN),
           "ROS_LOCALHOST_ONLY": "1"}
    env.pop("CYCLONEDDS_URI", None)
    if rmw == "rmw_fastrtps_cpp" and not shared_memory:
        profile.write_text(UDP_PROFILE)
        env.update(ROS_LOCALHOST_ONLY="0", FASTRTPS_DEFAULT_PROFILES_FILE=str(profile))
        isolate = ["unshare", "-rn", "sh", "-c",
                   'ip link set lo up && ip route add 224.0.0.0/4 dev lo && exec "$@"', "sh"]
    sign = {"none": 0, "back": -1, "forward": 1}[direction]
    spec = {"schedule": str(schedule), "duration": DURATION, "ready": READY,
            "steps": [(1.0 + 2 * i, sign * 30.0 * (i + 1)) for i in range(STEPS)]}
    # One shell starts everything, so that all processes share one namespace.
    # Its hint topic is moved so that nothing releases RECOVER's hold.
    script = "".join(
        f'"$0" "$1" node {n}{" -r /helix/recovery_hints:=/clock_step/hints" * (n == NODES[0])}'
        " >/dev/null 2>&1 &\n" for n in NODES)
    script += '"$0" "$1" observe "$2"; rc=$?; kill -9 $(jobs -p); exit $rc'
    env.update(LD_PRELOAD=str(shim), CLOCK_STEPS_FILE=str(schedule), CLOCK_STEP_TRACE=str(trace))
    preload = env.pop("LD_PRELOAD")
    rebuilds, stop = [], threading.Event()
    threading.Thread(target=watch_ports, args=(rebuilds, stop), daemon=True).start()
    done = subprocess.run(
        [*isolate, *pin, "env", f"LD_PRELOAD={preload}", "bash", "-c", script, *SCENARIO,
         json.dumps(spec)], env=env, capture_output=True, text=True, timeout=120)
    stop.set()
    if not done.stdout.strip():  # FastDDS 2.6.12 sometimes crashes; that is a result too
        return {"observer_crashed": done.stderr.strip().splitlines()[-1:]}
    seen = json.loads(done.stdout.strip().splitlines()[-1])
    start = seen["start"]
    arrivals = [0.0, *seen["zero"], DURATION]
    published = [float(line.split()[0]) - start for line in trace.read_text().splitlines()]
    published = [t for t in published if 0 <= t <= DURATION]
    rebuilt = [t - start for t, _ in rebuilds if t >= start]
    gaps = [(b - a, sum(a - 0.1 <= t <= b + 0.1 for t in rebuilt))
            for a, b in zip(arrivals, arrivals[1:]) if b - a > GAP]
    return {
        "longest_publish_pause_s": round(max(
            b - a for a, b in zip(published, published[1:])), 3),
        "longest_delivery_gap_s": round(max(
            b - a for a, b in zip(arrivals, arrivals[1:])), 3),
        f"delivery_gaps_over_{GAP}_s": [round(g, 3) for g, _ in gaps],
        "of_which_with_a_port_rebuild": sum(n > 0 for _, n in gaps),
        "port_rebuilds": len(rebuilt), "observer_stalls": len(seen["observer stall"]),
        "observer_crashed_at_exit": done.returncode != 0}


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True)
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--cpus", default="3,4")
    args = parser.parse_args()
    results = []
    hogs = [subprocess.Popen(["taskset", "-c", c, sys.executable, "-c", "while True: pass"])
            for c in args.cpus.split(",")[:2]]
    try:
        with tempfile.TemporaryDirectory() as tmp:
            for rmw, direction, shared_memory in CONDITIONS:
                runs = [run(rmw, direction, shared_memory, args.cpus, Path(tmp))
                        for _ in range(args.repeat)]
                results.append({"rmw": rmw, "steps": direction, "shared_memory": shared_memory,
                                "steps_per_run": STEPS if direction != "none" else 0, "runs": runs})
                print(rmw, direction, "shared memory" if shared_memory else "no shared memory",
                      [tuple(r.values()) for r in runs], flush=True)
    finally:
        for h in hogs:
            h.kill()
    commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=REPO,
                            capture_output=True, text=True).stdout.strip()
    Path(args.out).write_text(json.dumps({
        "kind": "software test; emulated wall-clock steps; no robot",
        "command": "python3 scripts/clock_step_transport.py --out results/clock_step_transport.json",
        "code": f"{commit} or its child commit", "load": "2 CPUs shared with 2 busy loops",
        "conditions": results}, indent=1) + "\n")


if __name__ == "__main__":
    main()
