#!/usr/bin/env python3
"""Measure the software stop chain, link by link, with and without failures.

    RECOVER stop thread -> /helix/cmd_vel -> twist_mux -> /cmd_vel -> driver

A stand-in navigation node commands 0.3 m/s the whole time. The driver is a
stand-in too: it records /cmd_vel, and the report says what a driver would do
that keeps the last command ("hold-last") and one that zeroes its output after
0.5 s without a command ("deadman"). Which of the two a real GO2 resembles is
not known. Nothing here is evidence about the robot.

    stop_chain_faults.py --out results/stop_chain_faults.json [--rmw ...] [--repeat 3]

Needs a sourced workspace and twist_mux. Uses its own ROS domain on localhost.
Load is made with two busy loops; everything is pinned to --cpus.
"""
import argparse
import json
import os
import signal
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path

DEADMAN_SEC = 0.5
CRUISE = 0.3
STOP_AT = 2.0      # the STOP hint
FAIL_AT = 5.0      # the failure
RESTORE_AT = 8.0   # SIGCONT or restart
END = 11.0
REPO = Path(__file__).resolve().parent.parent
MUX_YAML = REPO / "src" / "helix_bringup" / "config" / "twist_mux.yaml"

# name: (process, failure, restore, STOP hint time or None)
CASES = {
    "hold, no failure": (None, None, None, STOP_AT),
    "hold, RECOVER killed": ("recover", "KILL", None, STOP_AT),
    "hold, RECOVER killed and restarted": ("recover", "KILL", "restart", STOP_AT),
    "hold, RECOVER frozen 3 s": ("recover", "STOP", "CONT", STOP_AT),
    "hold, mux killed": ("mux", "KILL", None, STOP_AT),
    "hold, mux killed and restarted": ("mux", "KILL", "restart", STOP_AT),
    "hold, mux frozen 3 s": ("mux", "STOP", "CONT", STOP_AT),
    "hold, nav killed": ("nav", "KILL", None, STOP_AT),
    "cruise, nav killed": ("nav", "KILL", None, None),
    "cruise, nav frozen 3 s": ("nav", "STOP", "CONT", None),
    "cruise, mux killed, then STOP": ("mux", "KILL", None, FAIL_AT + 1.0),
    # Not part of HELIX: the smallest addition, tried with a stock twist_mux lock.
    "hold, RECOVER killed, liveness lock": ("recover", "KILL", None, STOP_AT),
}


# ── Processes under test ─────────────────────────────────────────────────────

def run_delay_ns(tid="self"):
    """Time a thread was runnable but waited for a CPU (Linux schedstat)."""
    path = "/proc/thread-self/schedstat" if tid == "self" else f"/proc/self/task/{tid}/schedstat"
    with open(path) as f:
        return int(f.read().split()[1])


def trace_publishes(node, path):
    """Log (before, after, CPU wait so far) for every zero RECOVER publishes."""
    out, publish = open(path, "w", buffering=1), node._pub_cmd.publish

    def traced(msg):
        before = time.monotonic()
        publish(msg)
        out.write(f"{before} {time.monotonic()} {run_delay_ns()}\n")

    node._pub_cmd.publish = traced


def role_recover(trace, liveness):
    import rclpy
    from helix_recovery.recovery_node import RecoveryNode
    from rclpy.parameter import Parameter
    from std_msgs.msg import Bool
    rclpy.init()
    node = RecoveryNode()
    node.set_parameters([
        Parameter("enabled", value=True), Parameter("mux_output_topic", value="/cmd_vel")])
    node.trigger_configure()
    node.trigger_activate()
    trace_publishes(node, trace)
    if liveness == "1":
        pub = node.create_publisher(Bool, "/helix/recover_alive", 1)
        node.create_timer(0.1, lambda: pub.publish(Bool(data=False)))
    rclpy.spin(node)


def role_monitors():
    """The real watchdog path: HeartbeatMonitor and DIAGNOSE."""
    import rclpy
    from helix_core.heartbeat_monitor import HeartbeatMonitor
    from helix_diagnosis.diagnosis_node import DiagnosisNode
    from rclpy.executors import SingleThreadedExecutor
    rclpy.init()
    executor = SingleThreadedExecutor()
    for node in (HeartbeatMonitor(), DiagnosisNode()):
        node.trigger_configure()
        node.trigger_activate()
        executor.add_node(node)
    executor.spin()


def role_nav():
    import rclpy
    from geometry_msgs.msg import Twist
    rclpy.init()
    pub = rclpy.create_node("nav_stand_in").create_publisher(Twist, "/nav/cmd_vel", 10)
    msg = Twist()
    msg.linear.x = CRUISE
    while True:
        pub.publish(msg)
        time.sleep(0.05)


# ── Orchestrator, observer and driver stand-in ───────────────────────────────

def run_case(name, rmw, cpus, tmp):
    import rclpy
    from geometry_msgs.msg import Twist

    from helix_msgs.msg import FaultEvent, RecoveryHint
    target, failure, restore, stop_at = CASES[name]
    lock = "liveness lock" in name
    trace = Path(tmp) / "publishes"
    trace.unlink(missing_ok=True)
    yaml = Path(tmp) / "mux.yaml"
    text = MUX_YAML.read_text()
    if lock:  # masks nav (50), not HELIX (100), once RECOVER's messages stop
        text = text.replace("/helix/_twist_mux_unused_lock", "/helix/recover_alive").replace(
            "timeout:  0.0", "timeout:  0.5").replace("priority: 0", "priority: 60")
    yaml.write_text(text)
    pin = ["taskset", "-c", cpus, sys.executable, __file__, "--role"]
    from ament_index_python.packages import get_package_prefix
    mux = os.path.join(get_package_prefix("twist_mux"), "lib", "twist_mux", "twist_mux")
    commands = {
        "recover": [*pin, "recover", str(trace), "1" if lock else "0"],
        "monitors": [*pin, "monitors"],
        "nav": [*pin, "nav"],
        "mux": ["taskset", "-c", cpus, mux, "--ros-args", "--params-file", str(yaml),
                "-r", "cmd_vel_out:=/cmd_vel"],
    }

    def start(key):
        return subprocess.Popen(
            commands[key], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    node = rclpy.create_node("stop_chain_observer")
    log = {k: [] for k in ("helix", "driver", "faults", "hints", "beats")}

    def on(key, value):
        return lambda m: log[key].append((time.monotonic(), value(m)))

    from std_msgs.msg import String
    subs = [
        node.create_subscription(Twist, "/helix/cmd_vel", on("helix", lambda m: m.linear.x), 50),
        node.create_subscription(Twist, "/cmd_vel", on("driver", lambda m: m.linear.x), 50),
        node.create_subscription(FaultEvent, "/helix/faults", on(
            "faults", lambda m: f"{m.fault_type} {m.node_name} {'/'.join(m.context_values[:1])}"), 50),
        node.create_subscription(RecoveryHint, "/helix/recovery_hints", on(
            "hints", lambda m: m.suggested_action), 50),
        node.create_subscription(String, "/helix/heartbeat", on("beats", lambda m: m.data), 50),
    ]
    hints = node.create_publisher(RecoveryHint, "/helix/recovery_hints", 10)
    procs = {k: start(k) for k in commands}

    def spin_until(end, done=lambda: False):
        while time.monotonic() < end and not done():
            rclpy.spin_once(node, timeout_sec=0.01)
        return done()

    try:
        if not spin_until(time.monotonic() + 40, lambda: (
                log["driver"] and hints.get_subscription_count() >= 2
                and {"helix_recovery_node", "helix_diagnosis_node"} <= {b for _, b in log["beats"]})):
            raise RuntimeError(f"{name}: processes did not come up")
        spin_until(time.monotonic() + 1.0)
        t0 = time.monotonic()
        events = [(END, None)]
        if stop_at is not None:
            events.append((stop_at, lambda: hints.publish(
                RecoveryHint(suggested_action="STOP_AND_HOLD", rule_matched="R1"))))
        if target:
            events.append((FAIL_AT, lambda: procs[target].send_signal(
                getattr(signal, f"SIG{failure}"))))
        if restore == "CONT":
            events.append((RESTORE_AT, lambda: procs[target].send_signal(signal.SIGCONT)))
        if restore == "restart":
            events.append((RESTORE_AT, lambda: procs.update({target: start(target)})))
        for at, action in sorted(events, key=lambda e: e[0]):
            spin_until(t0 + at)
            if action:
                action()
    finally:
        for p in procs.values():
            p.kill()
            p.wait()
        for s in subs:
            node.destroy_subscription(s)
        node.destroy_node()
    rel = {k: [(t - t0, v) for t, v in log[k] if t >= t0] for k in log}
    published = [tuple(map(float, line.split())) for line in trace.read_text().splitlines()]
    published = [(b - t0, a - t0, w / 1e9) for b, a, w in published if b >= t0]
    return summarise(name, rmw, rel, published, stop_at)


def moving_intervals(commands, deadman, begin):
    """[start, end] intervals after ``begin`` in which a driver would be moving."""
    out = []
    for (t, v), (nxt, _) in zip(commands, [*commands[1:], (END, None)]):
        stop = min(nxt, t + deadman) if deadman else nxt
        lo, hi = max(t, begin), min(stop, END)
        if v != 0.0 and hi > lo:
            if out and lo - out[-1][1] < 1e-6:
                out[-1][1] = hi
            else:
                out.append([lo, hi])
    return [[round(a, 2), round(b, 2)] for a, b in out]


def longest_gap(times, begin, end):
    points = [begin, *(t for t in times if begin < t < end), end]
    return round(max(b - a for a, b in zip(points, points[1:])), 3)


def summarise(name, rmw, rel, published, stop_at):
    driver, row = rel["driver"], {"case": name, "rmw": rmw}
    # A stop is under way 0.3 s after the hint; before that nav may still show.
    begin = FAIL_AT if stop_at is None else stop_at + 0.3
    row["moves_hold_last_s"] = moving_intervals(driver, None, begin)
    row["moves_deadman_s"] = moving_intervals(driver, DEADMAN_SEC, begin)
    row["faults"] = [(round(t, 2), f) for t, f in rel["faults"] if t > FAIL_AT - 1]
    row["hints"] = [(round(t, 2), h) for t, h in rel["hints"]]
    if name == "hold, no failure":
        zeros = {"published": [b for b, _, _ in published],
                 "at /helix/cmd_vel": [t for t, _ in rel["helix"]],
                 "at the driver": [t for t, v in driver if v == 0.0 and t > stop_at]}
        row["zeros"] = {k: len(v) for k, v in zeros.items()}
        row["longest_gap_s"] = {k: longest_gap(v, begin, END) for k, v in zeros.items()}
        row["hint_to_first_zero_at_driver_ms"] = round((zeros["at the driver"][0] - stop_at) * 1e3, 1)
        row["publish_call_max_ms"] = round(max(a - b for b, a, _ in published) * 1e3, 1)
        for key in ("at /helix/cmd_vel", "at the driver"):
            # Zeros carry no sequence number: pair them in order, valid if none is lost.
            n = min(len(zeros[key]), len(zeros["published"]))
            if abs(len(zeros[key]) - len(zeros["published"])) <= 1:
                delay = sorted(b - a for a, b in zip(zeros["published"][:n], zeros[key][:n]))
                row[f"latency_ms {key}"] = {
                    "median": round(statistics.median(delay) * 1e3, 2),
                    "p99": round(delay[int(0.99 * n)] * 1e3, 2), "max": round(delay[-1] * 1e3, 2)}
    return row



def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--role":
        globals()[f"role_{sys.argv[2]}"](*sys.argv[3:])
        return
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True)
    parser.add_argument("--rmw", nargs="*", default=["rmw_fastrtps_cpp", "rmw_cyclonedds_cpp"])
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--cpus", default="3,4")
    parser.add_argument("--case", nargs="*", default=list(CASES))
    parser.add_argument("--one-rmw", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not args.one_rmw:  # the RMW is fixed per process
        rows = []
        hogs = [subprocess.Popen(["taskset", "-c", c, sys.executable, "-c", "while True: pass"])
                for c in args.cpus.split(",")[:2]]
        try:
            for rmw in args.rmw:
                with tempfile.NamedTemporaryFile("r") as part:
                    env = {**os.environ, "RMW_IMPLEMENTATION": rmw, "ROS_DOMAIN_ID": "79",
                           "ROS_LOCALHOST_ONLY": "1"}
                    env.pop("CYCLONEDDS_URI", None)
                    subprocess.run(
                        ["taskset", "-c", args.cpus, sys.executable, __file__, "--one-rmw", rmw,
                         "--out", part.name, "--repeat", str(args.repeat), "--case", *args.case],
                        env=env, check=True)
                    rows += json.load(part)
        finally:
            for h in hogs:
                h.kill()
        commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=REPO,
                                capture_output=True, text=True).stdout.strip()
        Path(args.out).write_text(json.dumps({
            "kind": "software test with stand-ins for nav and driver; injected failures; no robot",
            "command": "python3 scripts/stop_chain_faults.py --out results/stop_chain_faults.json",
            "code": f"{commit} or its child commit", "load": "2 CPUs shared with 2 busy loops",
            "times": f"seconds; STOP hint {STOP_AT}, failure {FAIL_AT}, restore {RESTORE_AT}, end {END}",
            "runs": rows}, indent=1) + "\n")
        return
    import rclpy
    rclpy.init()
    rows = []
    with tempfile.TemporaryDirectory() as tmp:
        for _ in range(args.repeat):
            for name in args.case:
                rows.append(run_case(name, args.one_rmw, ",".join(
                    str(c) for c in sorted(os.sched_getaffinity(0))), tmp))
                r = rows[-1]
                print(f"{args.one_rmw[4:]:15s} {name:38s} moves: hold-last {r['moves_hold_last_s']}"
                      f" deadman {r['moves_deadman_s']}", flush=True)
    Path(args.out).write_text(json.dumps(rows))


if __name__ == "__main__":
    main()
