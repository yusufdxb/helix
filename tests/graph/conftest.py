"""Real processes on an isolated, localhost-only ROS graph. No hardware, no other machine."""

import ctypes
import faulthandler
import fcntl
import itertools
import os
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import warnings
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import get_rmw_implementation_identifier

HERE = Path(__file__).resolve().parent
_domains = itertools.count(os.getpid())
os.environ["ROS_LOCALHOST_ONLY"] = "1"

LATCHED = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


_libc = ctypes.CDLL(None)


def die_with_pytest():
    _libc.prctl(1, signal.SIGKILL)  # PR_SET_PDEATHSIG: nothing survives a SIGKILL of pytest either


_stuck: list = []
_status = [0]


@pytest.hookimpl(trylast=True)
def pytest_sessionfinish(session, exitstatus):
    _status[0] = int(exitstatus)


@pytest.hookimpl(trylast=True)
def pytest_unconfigure(config):
    if _stuck:  # a normal exit would wait for the hung middleware
        sys.stdout.flush()
        os._exit(_status[0])


def pytest_configure(config):
    def stop(signum, frame):
        pytest.exit("SIGTERM", returncode=143)  # runs the fixtures' cleanup, unlike the default action
    signal.signal(signal.SIGTERM, stop)


def free_domain():
    """(domain, lock file). No DDS socket may be open in it on this machine, because a leftover process
    would answer in place of ours, and the lock keeps parallel test runs out until the test ends."""
    used = set()
    for f in ("/proc/net/udp", "/proc/net/udp6"):
        for line in Path(f).read_text().splitlines()[1:]:
            used.add((int(line.split()[1].rsplit(":", 1)[1], 16) - 7400) // 250)
    # 215 to 232 lie above the ephemeral ports, and away from the low numbers people pick by hand.
    for _ in range(18):
        d = 215 + next(_domains) % 18
        if d in used:
            continue
        lock = open(f"{tempfile.gettempdir()}/helix_test_domain_{d}.lock", "w")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            lock.close()
            continue
        return d, lock
    raise RuntimeError("no free ROS domain")


def descendants(tag: str) -> list[int]:
    """Every live process started by the test with this tag, found by its inherited environment."""
    out = []
    for d in Path("/proc").iterdir():
        try:
            if (d.name.isdigit() and f"HELIX_TEST={tag}".encode() in (d / "environ").read_bytes().split(b"\0")
                    and (d / "stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"):
                out.append(int(d.name))
        except OSError:
            pass
    return out


def exe(pkg: str, name: str) -> str:
    return f"{get_package_prefix(pkg)}/lib/{pkg}/{name}"


class Graph:
    """One private domain: child processes plus an observer node in this process."""

    def __init__(self, tmp: Path):
        self.tmp = tmp
        self.domain, self.lock = free_domain()
        self.env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain), HELIX_TEST=str(tmp))
        self.procs: list[subprocess.Popen] = []
        self.seen: dict[str, list] = {}
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=self.domain)
        self.node = rclpy.create_node("observer", context=self.ctx)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)

    def without_shared_memory(self) -> None:
        """Fast DDS over loopback UDP for the processes started from now on. For tests that freeze or kill a
        subscriber and then need delivery: see the Fast DDS limit in docs/v3/command_safety.md."""
        if get_rmw_implementation_identifier() == "rmw_fastrtps_cpp":
            self.env.update(ROS_LOCALHOST_ONLY="0", FASTRTPS_DEFAULT_PROFILES_FILE=str(HERE / "fastdds_udp_loopback.xml"))

    def run(self, argv, name="proc", env=None) -> subprocess.Popen:
        log = open(self.tmp / f"{name}.{len(self.procs)}.log", "w")
        p = subprocess.Popen([str(a) for a in argv], stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                             preexec_fn=die_with_pytest,
                             env={**self.env, **(env or {})})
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
        """Leaves nothing behind, whether the test passed or not. Raises if it cannot."""
        try:
            for p in self.procs:
                for sig in (signal.SIGCONT, signal.SIGTERM):
                    try:
                        os.killpg(p.pid, sig)
                    except ProcessLookupError:
                        pass
            end = time.monotonic() + 10
            while (left := descendants(str(self.tmp))) and time.monotonic() < end:
                if time.monotonic() > end - 6:
                    for pid in left:
                        try:
                            os.kill(pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                for p in self.procs:
                    p.poll()
                time.sleep(0.05)
            assert not left, f"processes left running: {left}"
        finally:
            self.close_observer()

    def close_observer(self) -> None:
        """Seen once in about 700 Fast DDS tests, cause unknown: this process, not HELIX, hung here after
        every child was gone. Do not let that hang the run, but do not hide it: print the stack and warn."""
        def down():
            self.ex.shutdown()
            self.node.destroy_node()
            rclpy.shutdown(context=self.ctx)

        faulthandler.dump_traceback_later(90, exit=True)  # if the hang also blocks this thread
        t = threading.Thread(target=down, daemon=True)
        t.start()
        t.join(30)
        if t.is_alive():
            faulthandler.dump_traceback()
            warnings.warn("the observer's DDS teardown hung; its domain stays locked")
            _stuck.append(self)
        else:
            self.lock.close()
        faulthandler.cancel_dump_traceback_later()


@pytest.fixture
def graph(tmp_path):
    g = Graph(tmp_path)
    try:
        yield g
    finally:
        g.close()


class Shim:
    """A preloaded library steered through one int64 in a shared file."""

    def __init__(self, tmp: Path, source: str, var: str):
        so = tmp / f"{source}.so"
        subprocess.run(["gcc", "-shared", "-fPIC", "-O1", "-o", str(so), str(HERE / f"{source}.c"), "-ldl"], check=True)
        self.file = tmp / f"{source}.value"
        self.file.write_bytes(struct.pack("<q", 0))
        self.env = {"LD_PRELOAD": str(so), var: str(self.file)}

    def set(self, value: int) -> None:
        with open(self.file, "r+b") as f:  # in place: the processes have this inode mapped
            f.write(struct.pack("<q", value))


@pytest.fixture
def wall_clock(tmp_path):
    """Steps the wall clock of the processes started with .env."""
    s = Shim(tmp_path, "clockshim", "CLOCKSHIM_FILE")
    s.step = lambda seconds: s.set(int(seconds * 1e9))
    return s


@pytest.fixture
def stop_publisher(tmp_path):
    """Makes publishing on /helix/stop fail (1) or block for 3 s (2) in the processes started with .env."""
    return Shim(tmp_path, "pubshim", "PUBSHIM_FILE")
