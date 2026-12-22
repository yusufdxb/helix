"""Durations must not be measured on the wall clock (see helix_core/timebase.py)."""
import ast
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent / "src"
NODE_SOURCES = [
    p for p in sorted(SRC.glob("*/*/*.py")) if p.parent.name == p.parent.parent.name]


def _violations(path: Path):
    tree = ast.parse(path.read_text())
    stamps = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and all(
                isinstance(t, ast.Attribute) and t.attr in ("timestamp", "sec")
                for t in node.targets):
            stamps.update(id(n) for n in ast.walk(node.value))
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
            continue
        call = ast.unparse(node.func)
        if call == "time.time" and id(node) not in stamps:
            yield f"{path.name}:{node.lineno}: time.time() outside a message timestamp"
        if node.func.attr == "create_timer" and path.name != "timebase.py":
            yield f"{path.name}:{node.lineno}: use create_elapsed_timer or create_steady_timer"


def test_nodes_do_not_time_on_the_wall_clock():
    assert len(NODE_SOURCES) > 15
    assert [v for p in NODE_SOURCES for v in _violations(p)] == []


def test_the_check_detects_both_mistakes(tmp_path):
    bad = tmp_path / "bad.py"
    bad.write_text("now = time.time()\nself.create_timer(1, f)\nmsg.timestamp = time.time()\n")
    assert len(list(_violations(bad))) == 2
