"""Real processes on an isolated, localhost-only ROS graph. No hardware, no other machine."""

import itertools
import os
import signal
import struct
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

HERE = Path(__file__).resolve().parent
_domains = itertools.count(os.getpid())
os.environ["ROS_LOCALHOST_ONLY"] = "1"

LATCHED = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def free_domain() -> int:
    """A domain with no DDS socket open on this machine: leftovers or other users would join our graph."""
    used = set()
    for f in ("/proc/net/udp", "/proc/net/udp6"):
        for line in Path(f).read_text().splitlines()[1:]:
            used.add((int(line.split()[1].rsplit(":", 1)[1], 16) - 7400) // 250)
    for _ in range(100):
        d = 1 + next(_domains) % 100
        if d not in used:
            return d
    raise RuntimeError("no free ROS domain")


def exe(pkg: str, name: str) -> str:
    return f"{get_package_prefix(pkg)}/lib/{pkg}/{name}"


class Graph:
    """One private domain: child processes plus an observer node in this process."""

    def __init__(self, tmp: Path):
        self.tmp = tmp
        self.domain = free_domain()
        self.env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain))
        self.procs: list[subprocess.Popen] = []
        self.seen: dict[str, list] = {}
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=self.domain)
        self.node = rclpy.create_node("observer", context=self.ctx)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)

    def run(self, argv, name="proc", env=None) -> subprocess.Popen:
        log = open(self.tmp / f"{name}.{len(self.procs)}.log", "w")
        p = subprocess.Popen([str(a) for a in argv], stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                             env=dict(self.env, **(env or {})))
        p.log = Path(log.name)
        self.procs.append(p)
        return p

    def healer(self, spec: str, env=None, **params) -> subprocess.Popen:
        path = self.tmp / "test.spec"
        path.write_text(spec)
        argv = [exe("helix_healer", "helix_healer_node"), "--ros-args", "-p", f"spec:={path}",
                "-p", f"event_log:={self.tmp}/events.{len(self.procs)}.jsonl", "-p", f"log_dir:={self.tmp}/logs"]
        for k, v in params.items():
            argv += ["-p", f"{k}:={v}"]
        return self.run(argv, "healer", env)

    def watch(self, topic, typ, qos=LATCHED, get=lambda m: m.data):
        """Records (monotonic time, value) of every message."""
        rec = self.seen.setdefault(topic, [])
        self.node.create_subscription(typ, topic, lambda m: rec.append((time.monotonic(), get(m))), qos)
        return rec

    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.ex.spin_once(timeout_sec=0.02)

    def until(self, cond, timeout: float, what="condition"):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.ex.spin_once(timeout_sec=0.02)
            r = cond()
            if r:
                return r
        raise AssertionError(f"timed out after {timeout} s waiting for {what}\n{self.tail()}")

    def tail(self) -> str:
        return "\n".join(f"--- {p.log.name}\n" + "\n".join(p.log.read_text().splitlines()[-25:]) for p in self.procs)

    def events(self) -> list[dict]:
        import json
        out = []
        for f in sorted(self.tmp.glob("events.*.jsonl")):
            out += [json.loads(x) for x in f.read_text().splitlines()[1:]]
        return out

    def kinds(self, *kinds) -> list[dict]:
        return [e for e in self.events() if e["kind"] in kinds]

    def close(self) -> None:
        for p in self.procs:
            for s in (signal.SIGCONT, signal.SIGTERM):
                try:
                    os.killpg(p.pid, s)
                except ProcessLookupError:
                    pass
        for p in self.procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait(5)
        # Managed nodes run in their own process groups: anything still carrying our directory goes too.
        me = os.getpid()
        for d in Path("/proc").iterdir():
            try:
                if d.name.isdigit() and int(d.name) != me and str(self.tmp).encode() in (d / "cmdline").read_bytes():
                    os.kill(int(d.name), signal.SIGKILL)
            except (OSError, ValueError):
                pass
        self.ex.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


@pytest.fixture
def graph(tmp_path):
    g = Graph(tmp_path)
    yield g
    g.close()


class WallClock:
    """Steps the wall clock of the processes started with .env."""

    def __init__(self, tmp: Path):
        so = tmp / "clockshim.so"
        subprocess.run(["gcc", "-shared", "-fPIC", "-O1", "-o", str(so), str(HERE / "clockshim.c"), "-ldl"], check=True)
        self.file = tmp / "offset"
        self.file.write_bytes(struct.pack("<q", 0))
        self.env = {"LD_PRELOAD": str(so), "CLOCKSHIM_FILE": str(self.file)}

    def step(self, seconds: float) -> None:
        with open(self.file, "r+b") as f:  # in place: the processes have this inode mapped
            f.write(struct.pack("<q", int(seconds * 1e9)))


@pytest.fixture
def wall_clock(tmp_path):
    return WallClock(tmp_path)
