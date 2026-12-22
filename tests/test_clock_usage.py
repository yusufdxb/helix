"""Durations must not be measured on the wall clock (see helix_core/timebase.py).

A wall or node clock may only be read to fill a message timestamp. A line that
needs it for another good reason says so with a "wall-ok" comment.
"""
import ast
import re
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
NODE_SOURCES = [
    p for p in sorted((REPO / "src").glob("*/*/*.py"))
    if p.parent.name == p.parent.parent.name and p.name != "timebase.py"]
SCRIPTS = [*sorted((REPO / "scripts").rglob("*.py")), *sorted((REPO / "launch").glob("*.py")),
           *sorted((REPO / "src").glob("*/launch/*.py")), REPO / "benchmark_helix.py"]
CPP = [p for d in ("src", "include") for p in sorted((REPO / "src").glob(f"*/{d}/**/*.[ch]pp"))]

STAMP_FIELDS = {"timestamp", "sec", "stamp", "snapshot_time"}
STAMP_FUNCTIONS = {"_stamp"}
CPP_CLOCKS = re.compile(
    r"system_clock::now|high_resolution_clock|CLOCK_REALTIME|\bnow\(\)|system_time_now\(\)"
    r"|get_clock\(\)|create_timer\(")
CPP_FINE = re.compile(
    r"steady_clock::now\(\)|msg\.timestamp = system_time_now\(\);|double (\w+::)?system_time_now\(\)")


def _allowed(node) -> bool:
    if isinstance(node, ast.FunctionDef):
        return node.name in STAMP_FUNCTIONS
    return isinstance(node, ast.Assign) and all(
        isinstance(t, ast.Attribute) and t.attr in STAMP_FIELDS for t in node.targets)


def python_violations(path: Path, is_node: bool = True):
    text = path.read_text()
    lines, tree = text.splitlines(), ast.parse(text)
    fine = {id(n) for a in ast.walk(tree) if _allowed(a) for n in ast.walk(a)}
    found = []
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
            continue
        name = ast.unparse(node.func)
        wall = name in ("time.time", "time.time_ns", "datetime.now") and not (
            name == "datetime.now" and node.args)  # datetime.now(timezone.utc) is a label
        ros = node.func.attr == "now" and "clock" in name
        timer = is_node and node.func.attr == "create_timer"
        if ((wall or ros) and id(node) not in fine) or timer:
            if "wall-ok" not in lines[node.lineno - 1]:
                found.append(f"{path.name}:{node.lineno}: {name}()")
    return found


def cpp_violations(path: Path):
    return [
        f"{path.name}:{i}: {line.strip()}"
        for i, line in enumerate(path.read_text().splitlines(), 1)
        if CPP_CLOCKS.search(CPP_FINE.sub("", line.split("//")[0])) and "wall-ok" not in line]


def test_nodes_do_not_time_on_the_wall_clock():
    assert len(NODE_SOURCES) > 15
    assert [v for p in NODE_SOURCES for v in python_violations(p)] == []


def test_scripts_and_launch_files_do_not_time_on_the_wall_clock():
    assert len(SCRIPTS) > 10
    assert [v for p in SCRIPTS for v in python_violations(p, is_node=False)] == []


def test_cpp_does_not_time_on_the_wall_clock():
    assert len(CPP) >= 3
    assert [v for p in CPP for v in cpp_violations(p)] == []


def test_the_python_check_detects_each_mistake(tmp_path):
    bad = tmp_path / "bad.py"
    bad.write_text(
        "now = time.time()\n"
        "self.create_timer(1, f)\n"
        "dt = (self.get_clock().now() - self.last).nanoseconds\n"
        "clock = node.get_clock()\n"
        "start = clock.now()\n")
    assert len(python_violations(bad)) == 4
    good = tmp_path / "good.py"
    good.write_text(
        "msg.timestamp = time.time()\n"
        "msg.header.stamp = self.get_clock().now().to_msg()\n"
        "label = time.time()  # wall-ok: file name\n")
    assert python_violations(good) == []


def test_the_cpp_check_detects_each_mistake(tmp_path):
    bad = tmp_path / "bad.cpp"
    bad.write_text(
        "const double t = system_time_now();\n"
        "auto a = std::chrono::system_clock::now();\n"
        "auto b = this->now();\n"
        "auto c = get_clock()->now();\n"
        "timer_ = create_timer(1s, cb);\n")
    assert len(cpp_violations(bad)) == 5
    good = tmp_path / "good.cpp"
    good.write_text(
        "msg.timestamp = system_time_now();\n"
        "const auto tp = std::chrono::steady_clock::now();\n"
        "timer_ = node_->create_wall_timer(p, cb);  // steady, despite now() in its name\n")
    assert cpp_violations(good) == []
