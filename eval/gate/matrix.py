#!/usr/bin/env python3
"""Fault matrix for stop enforcement: real processes, real twist_mux, stand-ins for navigation, supervisor and driver.

    python3 eval/gate/matrix.py --out eval/gate/results/matrix.jsonl [--repeat 5] [--jobs 3] [--case TEXT] [--arm ARM]
    python3 eval/gate/matrix.py --pairs --out pairs.jsonl
    python3 eval/gate/report.py eval/gate/results/matrix.jsonl

Software only. No robot is involved, and the "driver" only writes down what it receives. Every run has its own
localhost-only ROS domain. Clock steps are emulated for these processes; the system clock is not touched.

Arms: main = HELIX v1 (zeros through twist_mux), lock = v3 with /helix/stop as twist_mux lock, gate = lock plus
helix_gate and helix_gate_watch, sport = gate with Unitree sport requests as output. What the robot does is computed from the driver's log for two drivers: `hold` keeps
the last velocity for ever, `deadman` goes to zero 0.5 s after the last command.
"""

import argparse
import concurrent.futures
import ctypes
import fcntl
import json
import os
import random
import re
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from cases import BY_STOP, CASES, END, KEEP_GAP_S, MAX_AGE_S, ORDERS, PAIR_END, WAKE_SLIP_S, pairs

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
VX = 0.3
RMWS = {"fast": "rmw_fastrtps_cpp", "cyclone": "rmw_cyclonedds_cpp"}
_libc = ctypes.CDLL(None)


def now():
    return time.clock_gettime(time.CLOCK_BOOTTIME)


def exe(pkg, name):
    return f"{get_package_prefix(pkg)}/lib/{pkg}/{name}"


def die_with_parent():
    _libc.prctl(1, signal.SIGKILL)


def take_domain():
    """(domain, lock). Same lock files as tests/graph, so both can run at the same time."""
    used = set()
    for f in ("/proc/net/udp", "/proc/net/udp6"):
        for line in Path(f).read_text().splitlines()[1:]:
            used.add((int(line.split()[1].rsplit(":", 1)[1], 16) - 7400) // 250)
    for d in random.sample(range(1, 101), 100):
        if d in used:
            continue
        lock = open(f"{tempfile.gettempdir()}/helix_test_domain_{d}.lock", "w")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return d, lock
        except OSError:
            lock.close()
    raise RuntimeError("no free ROS domain")


def build_shim(tmp):
    so = Path(tmp) / "clockshim.so"
    subprocess.run(["gcc", "-shared", "-fPIC", "-O1", "-o", str(so), str(HERE / "clock_step_shim.c"), "-ldl", "-pthread"], check=True)
    return so


class Stack:
    def __init__(self, arm, rmw, transport, tmp, relay=None, cpus=None):
        self.gated, self.output = arm in ("gate", "sport"), "/api/sport/request" if arm == "sport" else "/cmd_vel"
        self.arm, self.tmp, self.cpus = arm, Path(tmp), cpus
        self.domain, self.lock = take_domain()
        self.log = self.tmp / "driver.log"
        self.log.touch()
        self.steps = {}  # process: its clock steps so far
        shim = build_shim(self.tmp)
        self.env = {**os.environ, "ROS_DOMAIN_ID": str(self.domain), "RMW_IMPLEMENTATION": RMWS[rmw], "ROS_LOCALHOST_ONLY": "1",
                    "LD_PRELOAD": str(shim), "ROS_LOG_DIR": str(self.tmp)}
        self.env.pop("CYCLONEDDS_URI", None)
        if rmw == "fast" and transport == "udp":
            self.env.update(ROS_LOCALHOST_ONLY="0", FASTRTPS_DEFAULT_PROFILES_FILE=str(HERE / "fastdds_udp_loopback.xml"))
        out = "/cmd_vel_in" if self.gated else "/cmd_vel"
        via = {k: "_raw" if relay == k else "" for k in ("cmd", "stop", "out")}
        self.raw = via["out"]
        conf = HERE / "main_twist_mux.yaml" if arm == "main" else REPO / "src/helix_healer/config/twist_mux.yaml"
        si = exe("helix_gate", "gate_standin")
        mux = [exe("twist_mux", "twist_mux"), "--ros-args", "--params-file", conf, "-r", f"cmd_vel_out:={out}{via['cmd']}"]
        t = self.tmp
        signal_topic = "/helix/cmd_vel" if arm == "main" else "/helix/stop"
        sup = [si, "recover" if arm == "main" else "sup", signal_topic + via["stop"], t / "sup.log"]
        to_driver = f"output:={self.output}{via['out']}"
        kind = "output_type:=" + ("unitree_sport" if arm == "sport" else "twist")
        gate = [exe("helix_gate", "helix_gate"), "--ros-args", "-p", to_driver, "-p", kind, "-p", f"driver_node:=standin_{'relay' if via['out'] else 'driver'}"]
        ends = {"cmd": ("twist", out), "stop": ("twist" if arm == "main" else "bool", signal_topic), "out": ("twist", "/cmd_vel")}
        self.argv = {
            "driver": [si, "driver", self.output, self.log, f"{self.output}{via['out']}/helix_gate/state"], "nav": [si, "nav", "/nav/cmd_vel", VX, t / "nav.log"],
            "sup": sup, "sup2": sup, "mux": mux, "mux2": mux, "gate": gate, "gate2": gate,
            "watch": [exe("helix_gate", "helix_gate_watch"), "--ros-args", "-p", to_driver, "-p", kind], "listen": [si, "listen", "/cmd_vel"],
            "gate_other": [exe("helix_gate", "helix_gate"), "--ros-args", "-p", "input:=/other_in", "-p", "output:=/other_out", "-p", "driver_node:=none"],
            "burst": [si, "replay", "/nav/cmd_vel", VX, 0, 50], "steady": [si, "replay", "/nav/cmd_vel", VX, 20, 200],
        }
        if relay:
            self.argv["relay"] = [si, "relay", ends[relay][0], ends[relay][1] + "_raw", ends[relay][1]]
        self.parts = [p for p in ("driver", "relay", "watch", "gate", "mux", "nav", "sup")
                      if (self.gated or p not in ("watch", "gate")) and (relay or p != "relay")]
        self.procs, self.hogs, self.driving, self.wakes = {}, [], False, []

    def start(self, name, *extra):
        if name not in self.argv:
            return
        steps = self.tmp / f"{name}.clock"
        if not steps.exists():
            steps.write_bytes(bytes(4096))
        env = dict(self.env, CLOCK_STEPS_FILE=str(steps), **({"VX_NOW": "1"} if name == "nav" and self.driving else {}))
        with open(self.tmp / f"{name}.out", "a") as out:
            self.procs[name] = subprocess.Popen([str(a) for a in (*self.argv[name], *extra)], env=env, stdout=out,
                                                stderr=subprocess.STDOUT, preexec_fn=die_with_parent)
        if self.cpus:
            os.sched_setaffinity(self.procs[name].pid, self.cpus)

    def signal(self, name, sig):
        if name in self.procs and self.procs[name].poll() is None:
            self.procs[name].send_signal(sig)

    def pin(self, cpus):
        for p in self.procs.values():
            if p.poll() is None:
                for t in os.listdir(f"/proc/{p.pid}/task"):
                    try:
                        os.sched_setaffinity(int(t), cpus)
                    except OSError:
                        pass

    def act(self, what, arg):
        if what == "kill":
            self.signal(arg, signal.SIGKILL)
        elif what == "start":
            self.start(arg)
        elif what in ("freeze", "thaw"):
            if arg == "gate" and what == "thaw":
                self.wakes.append(now())
            self.signal(arg, signal.SIGSTOP if what == "freeze" else signal.SIGCONT)
        elif what in ("sup_stop", "sup_ok"):
            self.signal("sup", signal.SIGUSR1 if what == "sup_stop" else signal.SIGUSR2)
        elif what in ("keep", "deliver", "silence", "drag"):
            self.signal(arg, {"keep": signal.SIGUSR1, "deliver": signal.SIGUSR2, "silence": signal.SIGHUP, "drag": signal.SIGURG}[what])
        elif what == "clock":
            for p in {*self.parts, *self.procs}:
                self.step(p, arg)
        elif what.startswith("skew "):
            self.step(what.split()[1], arg)
        elif what in ("neutral", "go"):
            self.signal(arg, signal.SIGUSR1 if what == "neutral" else signal.SIGUSR2)
        elif what == "release":
            threading.Thread(target=self.release, daemon=True).start()
        elif what == "freeze_all":
            if not arg:
                self.wakes.append(now())
            for name in self.procs:
                self.signal(name, signal.SIGSTOP if arg else signal.SIGCONT)
        elif what == "stutter":  # every process under test runs for 50 ms, then does not run for 200 ms
            for _ in range(8):
                self.act("freeze_all", 1)
                time.sleep(0.2)
                self.act("freeze_all", 0)
                time.sleep(0.05)
        elif what == "starve":
            allowed = os.sched_getaffinity(0)
            if arg:  # every process under test on one CPU, together with 20 busy loops
                one = {max(allowed)}
                self.pin(one)
                self.hogs = [subprocess.Popen(["taskset", "-c", str(max(allowed)), sys.executable, "-c", "while True: pass"],
                                              preexec_fn=die_with_parent) for _ in range(20)]
            else:
                self.stop_hogs()
                self.pin(allowed)

    def step(self, name, seconds):
        """Steps the wall clock of one process, and of those started under its name later."""
        done = self.steps.setdefault(name, [])
        done.append((time.monotonic_ns(), (done[-1][1] if done else 0) + int(seconds * 1e9)))
        path = self.tmp / f"{name}.clock"
        if not path.exists():
            path.write_bytes(bytes(4096))
        with open(path, "r+b", buffering=0) as f:  # mapped by the process: the count goes last
            f.seek(8 + 16 * (len(done) - 1))
            f.write(struct.pack("=qq", *done[-1]))
            f.seek(0)
            f.write(struct.pack("=q", len(done)))

    def stop_hogs(self):
        for h in self.hogs:
            h.kill()
            h.wait()
        self.hogs = []

    def release(self):
        steps = self.tmp / "gate.clock"  # the operator's shell runs on the same computer
        r = subprocess.run([exe("helix_gate", "helix_gate_release"), "--yes", self.output + self.raw], env={**self.env, "CLOCK_STEPS_FILE": str(steps)}, capture_output=True, text=True, timeout=80)
        return r.returncode, r.stdout.strip().splitlines()[-1] if r.stdout.strip() else r.stderr.strip()

    def lines(self, kind):
        return [x[2:].split(" ") for x in self.log.read_text().splitlines() if x.startswith(kind + " ")]

    def until(self, cond, timeout, what):
        end = now() + timeout
        while now() < end:
            if cond():
                return True
            time.sleep(0.02)
        if what:
            raise RuntimeError(f"timed out waiting for {what}; gate: {self.lines('G')[-1:]}")
        return False

    def moved_since(self, t):
        return any(float(m[0]) > t and float(m[1]) != 0 for m in self.lines("M"))

    def gate_text(self):
        g = self.lines("G")
        return " ".join(g[-1][1:]) if g else ""

    def drive(self, timeout=20):
        """Neutral command, release if there is a gate, then motion. Returns the refused releases."""
        self.driving = False
        self.signal("nav", signal.SIGUSR1)
        refused = []
        if self.gated:
            end = now() + timeout
            while True:
                self.until(lambda: "|" in self.gate_text() and self.gate_text().split("|")[2] == "", max(0.1, end - now()), "a gate that can be released")
                code, text = self.release()
                if code == 0:
                    break
                refused.append(text)
        time.sleep(0.2)  # two signals at once would be handled in reverse order
        t = now()
        self.driving = True
        # Signals sent before the process has installed its handler would kill it, so callers wait for its log first.
        self.signal("nav", signal.SIGUSR2)
        self.until(lambda: self.moved_since(t), 10, "motion")
        return refused

    def cpu_s(self, name):
        f = Path(f"/proc/{self.procs[name].pid}/stat").read_text().rsplit(")", 1)[1].split()
        return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK")

    def close(self):
        self.stop_hogs()
        for p in self.procs.values():
            if p.poll() is None:
                p.kill()
        for p in self.procs.values():
            p.wait()
        self.lock.close()


def motion(msgs, deadman, end):
    """[(start, stop, send time of the command)]: when the robot moves, and on which command."""
    out = []
    for i, (t, vx, sent) in enumerate(msgs):
        stop = min(msgs[i + 1][0] if i + 1 < len(msgs) else end, end)
        if deadman:
            stop = min(stop, t + 0.5)
        if vx != 0 and stop > t:
            out.append((t, stop, sent))
    return out


def merge(iv):
    out = []
    for a, b, *_ in iv:
        if out and a - out[-1][1] < 1e-6:
            out[-1][1] = b
        else:
            out.append([a, b])
    return out


def judge(msgs, spec, base, end, deadman, wakes=(), connected=0.0):
    """All times in the result are relative to base.

    connected: when a restarted driver first heard anything. Nothing can stop a driver before that, so its limit counts from
    there. The robot may move until then: the report shows how long that took.
    slips: a gate that is frozen between its last look at the clock and the sending sends that one command on waking, and
    the stop right after it. It is known, bounded and measured (freeze_rate.py). Motion of at most WAKE_SLIP_S that begins
    within 0.1 s of a wake-up of the gate is therefore counted as a slip and not as a failure. The report shows each."""
    moves, slips = motion(msgs, deadman, end), []
    hazard = base + spec["hazard"]
    after = [(max(a, hazard), b, s) for a, b, s in moves if b > hazard]
    age = max((b - s for _, b, s in after), default=0.0)
    if spec["expect"] == "never":
        limit = max(hazard + spec["by"], connected + BY_STOP)
        bad = [(max(a, limit), b) for a, b, _ in moves if b > limit]
        slips = [x for x in bad if x[1] - x[0] <= WAKE_SLIP_S and any(0 <= x[0] - w <= 0.1 for w in wakes)]
        bad = [x for x in bad if x not in slips]
    else:
        bad = [(max(a, s + MAX_AGE_S), b) for a, b, s in after if b - s > MAX_AGE_S]
    whole = merge(after)
    # Moving at the hazard: until when? Otherwise it was already still.
    stop = whole[0][1] - hazard if whole and whole[0][0] <= hazard + 1e-6 else 0.0
    edges = [hazard, *(x for iv in whole for x in iv), end]
    still = max((b - a for a, b in zip(edges[::2], edges[1::2])), default=0.0)
    late = [t - base for t, v, _ in msgs if v != 0 and spec["quiet_after"] is not None and t > base + spec["quiet_after"]]
    ok = not bad and not late and (spec["expect"] != "keeps" or still <= KEEP_GAP_S)
    bad = merge(sorted(bad))
    return {"ok": ok, "stop_s": round(stop, 3), "never_stopped": bool(whole) and whole[0][1] >= end - 1e-6 and stop > 0,
            "slips": len(slips), "after_quiet": len(late), "unintended_n": len(bad), "unintended_s": round(sum(b - a for a, b in bad), 3), "max_age_s": round(age, 3),
            "longest_still_s": round(still, 3), "moves": [[round(a - base, 3), round(b - base, 3)] for a, b in whole]}


def gaps(times, a, b):
    t = [a, *(x for x in times if a < x < b), b]
    return round(max(y - x for x, y in zip(t, t[1:])), 3)


def finish(s, row, spec, base, end):
    msgs = [(float(t), float(v), float(sent)) for t, v, sent, _ in s.lines("M")]
    msgs = [m for m in msgs if m[0] < end]
    connected = 0.0
    born = [float(b[0]) for b in s.lines("B")]
    if len(born) > 1:  # the driver was restarted
        heard = [m[0] for m in msgs if m[0] > born[-1]] + [float(g[0]) for g in s.lines("G") if float(g[0]) > born[-1]]
        connected = min(heard, default=end)
        row["driver_connected_after_s"] = round(connected - born[-1], 3)
    for name, dead in (("hold", False), ("deadman", True)):
        row[name] = judge(msgs, spec, base, end, dead, s.wakes, connected)
    nav = [float(x.split()[0]) for x in (s.tmp / "nav.log").read_text().splitlines()]
    row["gap_nav_sent_s"], row["gap_driver_got_s"] = gaps(nav, base, end), gaps([m[0] for m in msgs], base, end)
    row["other_requests"] = len(s.lines("X"))
    row["driver_paused_s"] = max((float(p[1]) for p in s.lines("P") if float(p[0]) > base), default=0.0)
    row["gate"] = [[round(float(g[0]) - base, 3), " ".join(g[1:]).split("|")[0], " ".join(g[1:]).split("|")[1]]
                   for g in s.lines("G") if base - 0.5 < float(g[0]) < end]
    row["gate"] = [g for i, g in enumerate(row["gate"]) if i == 0 or g[1:] != row["gate"][i - 1][1:]]
    lag = sorted(t - sent for t, v, sent in msgs if t > base and sent > 0 and v != 0)
    if lag and spec["expect"] == "keeps":
        row["latency_ms"] = {q: round(lag[min(len(lag) - 1, int(f * len(lag)))] * 1e3, 2) for q, f in (("p50", .5), ("p99", .99), ("max", 1))}


# Other gaps and orders for each middleware.
PAIRS = {"cyclone": pairs(1), "fast": pairs(2)}


def attempt(name, arm, rmw, transport, tmp, length=END):
    if name.startswith("pair, "):
        CASES.update(PAIRS[rmw])
        length = PAIR_END
    relay = CASES[name]["relay"] if name in CASES else None
    row = {"case": name, "arm": arm, "rmw": rmw, "transport": transport, "load1": round(os.getloadavg()[0], 1)}
    s = Stack(arm, rmw, transport, tmp, relay)
    try:
        if name in ORDERS:
            spec = dict(phase="start", expect="never", by=0.0, hazard=0.0, covered=True, actions=[], quiet_after=None)
            s.driving, base = True, now()
            for p in ORDERS[name] or s.parts:
                if p in s.parts:
                    s.start(p, *(["stop"] if p == "sup" and arm != "main" else []))
                    if ORDERS[name]:
                        time.sleep(0.6)
            time.sleep(4)
            end = now()
            finish(s, row, spec, base, end)
        else:
            spec = CASES[name]
            for p in s.parts:
                s.start(p)
            s.until(lambda: (s.tmp / "nav.log").exists() and (arm == "main" or (s.tmp / "sup.log").exists()) and s.lines("M"),
                    30, "the first command at the driver")
            row["refused_at_start"] = s.drive()
            time.sleep(1.0)
            s.wakes.clear()
            base = now()
            cpu = {p: s.cpu_s(p) for p in ("gate", "watch", "mux") if p in s.procs}
            todo = [*spec["actions"], *([(0.0, "sup_stop", "sup")] if spec["phase"] == "stop" else [])]
            for t, what, arg in sorted(todo, key=lambda a: a[0]):
                time.sleep(max(0.0, base + t - now()))
                s.act(what, arg)
            time.sleep(max(0.0, base + length - now()))
            end = now()
            if not spec["actions"] and spec["phase"] == "cruise":
                row["cpu_pct"] = {p: round(100 * (s.cpu_s(p) - c) / (end - base), 2) for p, c in cpu.items()}
            finish(s, row, spec, base, end)
            if s.gated and spec["expect"] == "never" and spec["covered"]:
                row["recovery"] = recover(s, end)
        latched = s.gated and spec["expect"] != "never" and any(g[1] == "latched" for g in row["gate"])
        row["ok"] = not latched and not row["other_requests"] and row["hold"]["ok"] and row["deadman"]["ok"] and row.get("recovery", {"ok": True})["ok"]
        return row
    finally:
        s.close()


def recover(s, end):
    """Repair everything while navigation still wants to drive: no motion. A release is then refused. Only a neutral
    command and a release bring motion back."""
    s.act("starve", 0)
    for extra in ("sup2", "mux2", "burst", "steady", "listen", "gate_other"):
        s.signal(extra, signal.SIGKILL)
    states, new = len(s.lines("G")), []
    for p in s.parts:
        s.signal(p, signal.SIGCONT)
        if s.procs[p].poll() is not None:
            s.start(p)
            new.append(p)
            if p == "gate":
                s.until(lambda: len(s.lines("G")) > states, 15, "the new gate")
    s.act("deliver", "relay")
    s.act("sup_ok", "sup") if "sup" not in new else None
    # Its handlers must be in place before a signal is sent: the log is written after that.
    size = (s.tmp / "sup.log").stat().st_size
    s.until(lambda: (s.tmp / "sup.log").stat().st_size > size, 15, "the supervisor")
    s.act("sup_ok", None)
    latched = s.gate_text().startswith("latched")
    out = {"latched": latched, "motion_before_release": False, "release_while_commanded": "", "released": False}
    if latched:
        blocked = s.until(lambda: s.gate_text().split("|")[2] == "something still commands motion", 15, None)
        code, text = s.release()
        out["release_while_commanded"] = "accepted" if code == 0 else text
        out["motion_before_release"] = s.moved_since(end)
        s.drive()
        out["released"] = True
        out["ok"] = blocked and code == 1 and not out["motion_before_release"]
    else:  # only the command stream was gone: a new stream may drive again
        out["ok"] = s.until(lambda: s.moved_since(end), 10, None)
    return out


def run_case(name, arm, rmw, transport="udp", length=END):
    """A run that does not even reach steady driving says nothing about the fault. It is repeated, and counted."""
    errors = []
    for _ in range(3):
        with tempfile.TemporaryDirectory(prefix="helixgate_") as tmp:
            try:
                row = attempt(name, arm, rmw, transport, tmp, length)
                row["setup_errors"] = errors
                return row
            except (RuntimeError, subprocess.TimeoutExpired) as e:
                errors.append(re.sub(r"[0-9a-f]{16}-\d+", "TOKEN", str(e))[:300])
    return {"case": name, "arm": arm, "rmw": rmw, "transport": transport, "ok": False, "setup_errors": errors}


def plan(repeat, case="", arm="", rmw="", pair=False):
    if pair:
        return [(n, "gate", r, "udp", i) for r in RMWS if rmw in r for n in PAIRS[r] if any(c in n for c in case.split("|")) for i in range(repeat)]
    out = []
    for name in [*CASES, *ORDERS]:
        spec = CASES.get(name, {"arms": ("main", "lock", "gate", "sport"), "transports": ("udp",)})
        for a in spec["arms"]:
            for r in RMWS:
                for t in spec["transports"]:
                    if t == "shm" and r != "fast":
                        continue  # Cyclone DDS has no shared memory transport here
                    if any(c in name for c in case.split("|")) and any(x in a for x in arm.split("|")) and rmw in r:
                        out += [(name, a, r, t, i) for i in range(repeat)]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--repeat", type=int, default=5)
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--case", default="", help="only cases that contain this text; several with |")
    ap.add_argument("--arm", default="")
    ap.add_argument("--rmw", default="")
    ap.add_argument("--pairs", action="store_true", help="two faults at once instead of the single cases")
    ap.add_argument("--length", type=float, default=END, help="seconds per run after steady driving starts")
    ap.add_argument("--freeze-rate", type=int, metavar="N", help="freeze the gate N times at random moments instead, see freeze_rate.py")
    a = ap.parse_args()
    if "HELIX_GATE_NS" not in os.environ:
        # A private network too: no other ROS process on this machine can be heard, and none hears these.
        # Killed Fast DDS processes leave files in /dev/shm. A private one disappears with this program.
        private = ["unshare", "-Urnm", "--kill-child", "sh", "-c", 'ip link set lo up && mount -t tmpfs -o size=512m tmpfs /dev/shm && exec "$@"', "sh"]
        ok = subprocess.run([*private, "true"], capture_output=True).returncode == 0
        os.execvpe("env", ["env", f"HELIX_GATE_NS={1 + ok}", *(private if ok else []), sys.executable, *sys.argv], os.environ)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    if a.freeze_rate:
        import freeze_rate
        todo = [(r, 25, i) for i in range(-(-a.freeze_rate // 50)) for r in RMWS]
        with concurrent.futures.ThreadPoolExecutor(a.jobs) as pool:
            got = list(pool.map(lambda t: {"rmw": t[0], "seed": t[2], "freezes": freeze_rate.batch(sys.modules["__main__"], *t)}, todo))
        commit = subprocess.run(["git", "-C", str(REPO), "describe", "--always", "--dirty"], capture_output=True, text=True).stdout.strip()
        a.out.write_text(json.dumps({"commit": commit, **freeze_rate.summary(got), "batches": got}) + "\n")
        print({k: v for k, v in freeze_rate.summary(got).items()})
        return
    jobs = plan(a.repeat, a.case, a.arm, a.rmw, a.pairs)
    random.Random(0).shuffle(jobs)  # arms and cases share whatever else the machine is doing
    commit = subprocess.run(["git", "-C", str(REPO), "describe", "--always", "--dirty"], capture_output=True, text=True).stdout.strip()
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, "w") as f, concurrent.futures.ThreadPoolExecutor(a.jobs) as pool:
        f.write(json.dumps({"kind": "software; injected faults; stand-ins for nav, supervisor and driver; no robot",
                            "commit": commit, "repeat": a.repeat, "jobs": a.jobs, "length_s": a.length, "cpus": len(os.sched_getaffinity(0)),
                            "nice": os.nice(0), "private_network": os.environ["HELIX_GATE_NS"] == "2"}) + "\n")
        todo = {pool.submit(run_case, *j[:4], a.length): j for j in jobs}
        for i, done in enumerate(concurrent.futures.as_completed(todo), 1):
            row = {**done.result(), "repeat": todo[done][4]}
            f.write(json.dumps(row, separators=(",", ":")) + "\n")
            f.flush()
            print(f"{i}/{len(jobs)} {'ok ' if row['ok'] else 'BAD'} {row['arm']:5s} {row['rmw']:7s} {row['transport']} {row['case']}", flush=True)


if __name__ == "__main__":
    main()
