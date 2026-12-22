"""Tests for scripts/check_raw_recordings.py on throwaway git repositories."""
import bz2
import gzip
import hashlib
import importlib.util
import io
import json
import lzma
import os
import shutil
import sqlite3
import subprocess
import sys
import tarfile
import zipfile
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parent.parent
SCRIPT = REPO / "scripts" / "check_raw_recordings.py"
_spec = importlib.util.spec_from_file_location("check_raw_recordings", SCRIPT)
guard = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(guard)

MCAP = b"\x89MCAP0\r\n" + bytes(64)
ROS1 = b"#ROSBAG V2.0\n" + bytes(64)
ENV = {
    **{k: v for k, v in os.environ.items() if not k.startswith(("GIT_", "GITHUB_"))},
    "GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1",
    "GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@example.com",
    "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@example.com",
}


@pytest.fixture(scope="module")
def db3(tmp_path_factory):
    path = tmp_path_factory.mktemp("db") / "x"
    with sqlite3.connect(path) as db:
        db.execute("CREATE TABLE messages (id INTEGER)")
    return path.read_bytes()


class Repo:
    def __init__(self, path: Path):
        self.path = path

    def git(self, *args) -> str:
        return subprocess.run(
            ["git", *args], cwd=self.path, env=ENV, check=True,
            capture_output=True, text=True).stdout.strip()

    def commit(self, files: dict) -> str:
        """Write files (None deletes) and commit them."""
        for name, data in files.items():
            target = self.path / name
            if data is None:
                target.unlink()
            else:
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(data)
        self.git("add", "-A", "-f")
        self.git("commit", "-q", "--allow-empty", "-m", "c")
        return self.git("rev-parse", "HEAD")

    def check(self, *args, **env):
        return subprocess.run(
            [sys.executable, str(SCRIPT), *args], cwd=self.path, env={**ENV, **env},
            capture_output=True, text=True)

    def check_event(self, name, event):
        path = self.path.parent / "event.json"
        path.write_text(json.dumps(event))
        return self.check("--ci", GITHUB_EVENT_NAME=name, GITHUB_EVENT_PATH=str(path))


@pytest.fixture
def repo(tmp_path):
    r = Repo(tmp_path / "upstream")
    r.path.mkdir()
    r.git("init", "-q", "-b", "main")
    r.commit({"README.md": b"hello\n"})
    r.git("checkout", "-q", "-b", "work")
    return r


def clone(repo, *args) -> Repo:
    path = repo.path.parent / "clone"
    subprocess.run(
        ["git", "clone", "-q", *args, f"file://{repo.path}", str(path)], env=ENV, check=True)
    return Repo(path)


def push_event(ref, before, after, **extra):
    return {"ref": f"refs/heads/{ref}", "before": before, "after": after,
            "repository": {"default_branch": "main"}, **extra}


def pr_event(base_sha, head_sha):
    return {"pull_request": {
        "base": {"sha": base_sha, "ref": "main"}, "head": {"sha": head_sha}}}


# ── Content and names ────────────────────────────────────────────────────────

def _tar(name, data):
    out = io.BytesIO()
    with tarfile.open(fileobj=out, mode="w") as archive:
        info = tarfile.TarInfo(name)
        info.size = len(data)
        archive.addfile(info, io.BytesIO(data))
    return out.getvalue()


def _zip(name, data):
    out = io.BytesIO()
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as archive:
        archive.writestr(name, data)
    return out.getvalue()


@pytest.mark.parametrize("name", [
    "a.db3", "a.mcap", "a.bag", "A.MCAP", "run/bag_0.db3.zstd", "a.mcap.zst", "a.bag.gz",
    "a.bag.active", "a.db3-wal", "a.mcap.part01", "a.db3.aa", "a.bag.tar.gz"])
def test_recording_names_are_rejected(repo, name):
    repo.commit({name: b"x"})
    assert repo.check("--range", "main..HEAD").returncode == 1


@pytest.mark.parametrize("wrap", [
    lambda d: d, gzip.compress, bz2.compress, lzma.compress,
    lambda d: _tar("x.dat", d), lambda d: _zip("x.dat", d),
    lambda d: gzip.compress(_tar("x.dat", d)),
], ids=["plain", "gz", "bz2", "xz", "tar", "zip", "tgz"])
@pytest.mark.parametrize("kind", ["mcap", "ros1", "db3"])
def test_renamed_recordings_are_rejected(repo, db3, kind, wrap):
    data = {"mcap": MCAP, "ros1": ROS1, "db3": db3}[kind]
    repo.commit({"notes.txt": wrap(data)})
    done = repo.check("--range", "main..HEAD")
    assert done.returncode == 1, done.stdout + done.stderr
    assert "notes.txt" in done.stdout


@pytest.mark.parametrize("data", [
    b"\x28\xb5\x2f\xfd" + bytes(20), b"\x04\x22\x4d\x18" + bytes(20),
    gzip.compress(b"hello" * 1000)[:30], b"version https://git-lfs.github.com/spec/v1\n",
], ids=["zstd", "lz4", "truncated-gz", "lfs-pointer"])
def test_content_that_cannot_be_inspected_is_rejected(data):
    assert "cannot be inspected" in guard.inspect_content(data)


def test_corrupt_deflate_data_is_rejected_cleanly(repo):
    data = bytearray(gzip.compress(bytes(range(256)) * 50))
    data[10:40] = b"\xff" * 30
    repo.commit({"x.gz": bytes(data)})
    done = repo.check("--range", "main..HEAD")
    assert done.returncode == 1
    assert "cannot be inspected" in done.stdout and "Traceback" not in done.stderr


@pytest.mark.parametrize("encoding", ["utf-8", "ascii"])
def test_non_utf8_name_is_reported_cleanly(repo, encoding):
    repo.commit({os.fsdecode(b"caf\xe9.bag"): b"x"})
    done = repo.check("--range", "main..HEAD", PYTHONIOENCODING=encoding)
    assert done.returncode == 1
    assert "caf\\udce9.bag" in done.stdout and "Traceback" not in done.stderr


def test_large_file_is_rejected(repo):
    repo.commit({"ok.bin": b"a" * guard.MAX_BYTES})
    assert repo.check("--range", "main..HEAD").returncode == 0
    repo.commit({"big.bin": b"a" * (guard.MAX_BYTES + 1)})
    done = repo.check("--range", "main..HEAD")
    assert done.returncode == 1
    assert "big.bin" in done.stdout and "ok.bin" not in done.stdout


def test_normal_files_pass(repo):
    repo.commit({
        "src/bag_reader.py": b"import os\n", "docs/mcap.md": b"# mcap\n", "empty": b"",
        "bag/metadata.yaml": b"files: [bag_0.db3]\n", "a.db3.md": b"x", "BZh.txt": b"BZ",
        "data.json.gz": gzip.compress(b"{}"), "src.zip": _zip("a.py", b"x = 1\n"),
        "name with\nnewline \xc3\xa9.txt".encode().decode("latin-1"): b"x"})
    done = repo.check("--range", "main..HEAD")
    assert done.returncode == 0, done.stdout + done.stderr


# ── History ──────────────────────────────────────────────────────────────────

def test_bag_added_then_removed_still_fails(repo):
    added = repo.commit({"notes.dat": MCAP})
    repo.commit({"notes.dat": None})
    done = repo.check("--range", "main..HEAD")
    assert done.returncode == 1
    assert added[:12] in done.stdout


def test_bag_in_a_merged_side_branch_or_the_merge_itself_fails(repo):
    repo.git("checkout", "-q", "-b", "side")
    repo.commit({"side.dat": MCAP})
    repo.commit({"side.dat": None})
    repo.git("checkout", "-q", "work")
    repo.commit({"a.txt": b"a"})
    clean = repo.git("rev-parse", "HEAD")
    repo.git("merge", "-q", "--no-edit", "side")
    assert repo.check("--range", "main..HEAD").returncode == 1

    repo.git("reset", "-q", "--hard", clean)
    repo.git("checkout", "-q", "-b", "side2", "main")
    repo.commit({"b.txt": b"b"})
    repo.git("checkout", "-q", "work")
    repo.git("merge", "-q", "--no-commit", "--no-ff", "side2")
    (repo.path / "evil.dat").write_bytes(MCAP)
    repo.git("add", "-A")
    repo.git("commit", "-q", "-m", "merge")
    done = repo.check("--range", "main..HEAD")
    assert done.returncode == 1 and "evil.dat" in done.stdout


def test_files_already_on_the_base_are_not_blamed_on_the_branch(repo):
    """Merging main into a branch does not make main's history the branch's."""
    repo.git("checkout", "-q", "main")
    repo.commit({"old.mcap": MCAP})
    repo.git("checkout", "-q", "work")
    repo.commit({"a.txt": b"a"})
    repo.git("merge", "-q", "--no-edit", "main")
    assert repo.check("--range", "main..HEAD").returncode == 0


def test_allowlist_needs_both_path_and_hash(repo, monkeypatch):
    sha = hashlib.sha256(MCAP).hexdigest()
    monkeypatch.setattr(guard, "ALLOWED", {"ok/a.mcap": sha})
    monkeypatch.chdir(repo.path)
    good = repo.commit({"ok/a.mcap": MCAP})
    assert guard.check_commits(good, ["main"]) == []
    moved = repo.commit({"b.mcap": MCAP})
    assert [f[1] for f in guard.check_commits(moved, [good])] == ["b.mcap"]
    changed = repo.commit({"ok/a.mcap": MCAP + b"x"})
    assert [f[1] for f in guard.check_commits(changed, [moved])] == ["ok/a.mcap"]


def test_only_allowlisted_recordings_are_tracked():
    """An allowlisted recording may be deleted; its entry stays for the history."""
    tracked = subprocess.run(
        ["git", "ls-files", "-z"], cwd=REPO, check=True, capture_output=True
    ).stdout.decode().split("\0")
    assert {p for p in tracked if guard.inspect_name(p)} <= set(guard.ALLOWED)
    for path, sha in guard.ALLOWED.items():
        if (REPO / path).exists():
            assert hashlib.sha256((REPO / path).read_bytes()).hexdigest() == sha


# ── CI events ────────────────────────────────────────────────────────────────

def test_shallow_clone_is_completed(repo):
    repo.git("checkout", "-q", "main")
    repo.commit({"old.mcap": MCAP})
    base = repo.commit({"a.txt": b"a"})
    head = repo.commit({"b.txt": b"b"})
    shallow = clone(repo, "--depth", "1", "--branch", "main")
    done = shallow.check_event("push", push_event("main", base, head))
    assert done.returncode == 0, done.stdout + done.stderr
    assert "checking 1 commit(s)" in done.stdout


def test_shallow_clone_that_cannot_be_completed_is_an_error(repo):
    repo.commit({"b.txt": b"b"})
    shallow = clone(repo, "--depth", "1", "--branch", "work")
    shutil.rmtree(repo.path)
    assert shallow.check("--range", "HEAD~1..HEAD").returncode == 2


@pytest.mark.parametrize("before", ["0" * 40, "1234567890" * 4], ids=["new", "force-pushed"])
def test_push_without_a_usable_before(repo, before):
    repo.git("checkout", "-q", "main")
    main = repo.commit({"old.mcap": MCAP})
    repo.git("checkout", "-q", "-B", "work")
    clean = repo.commit({"a.txt": b"a"})
    bad = repo.commit({"x.dat": MCAP})
    c = clone(repo)
    assert c.check_event("push", push_event("work", before, clean)).returncode == 0
    assert c.check_event("push", push_event("work", before, bad)).returncode == 1
    # On the default branch there is nothing to compare with: check everything.
    assert c.check_event("push", push_event("main", before, main)).returncode == 1


@pytest.mark.parametrize("ref", ["refs/heads/work", "refs/tags/v1"])
def test_branch_stays_red_until_the_recording_leaves_its_history(repo, ref):
    bad = repo.commit({"x.dat": MCAP})
    removed = repo.commit({"x.dat": None})
    repo.git("tag", "-a", "v1", "-m", "v1")
    after = repo.git("rev-parse", "v1") if "tags" in ref else removed
    c = clone(repo)
    assert c.check_event("push", {**push_event("", bad, after), "ref": ref}).returncode == 1

    repo.git("reset", "-q", "--hard", "main")
    clean = repo.commit({"a.txt": b"a"})
    c.git("fetch", "-q", "origin", "+work:refs/remotes/origin/work")
    assert c.check_event("push", push_event("work", removed, clean)).returncode == 0


def test_push_to_main_checks_only_the_pushed_range(repo):
    repo.git("checkout", "-q", "main")
    before = repo.commit({"old.mcap": MCAP})
    after = repo.commit({"a.txt": b"a"})
    assert clone(repo).check_event("push", push_event("main", before, after)).returncode == 0


def test_push_to_main_checks_the_merged_commits(repo):
    before = repo.git("rev-parse", "main")
    repo.commit({"x.dat": MCAP})
    repo.commit({"x.dat": None})
    repo.git("checkout", "-q", "main")
    repo.git("merge", "-q", "--no-ff", "--no-edit", "work")
    c = clone(repo)
    event = push_event("main", before, repo.git("rev-parse", "main"))
    assert c.check_event("push", event).returncode == 1


def test_branch_deletion_passes(repo):
    head = repo.git("rev-parse", "HEAD")
    assert repo.check_event(
        "push", push_event("work", head, "0" * 40, deleted=True)).returncode == 0


@pytest.mark.parametrize("data, code", [(b"a", 0), (MCAP, 1)], ids=["clean", "bag"])
def test_pull_request_from_a_fork(repo, data, code):
    """Only refs/pull/N/merge is fetched, as actions/checkout does for a fork."""
    base = repo.git("rev-parse", "main")
    repo.commit({"x.dat": data})
    head = repo.commit({"x.dat": None})
    repo.git("checkout", "-q", "main")
    repo.commit({"later.txt": b"main moved on"})
    repo.git("checkout", "-q", "--detach")
    repo.git("merge", "-q", "--no-ff", "--no-edit", "work")
    repo.git("update-ref", "refs/pull/1/merge", "HEAD")
    repo.git("checkout", "-q", "main")
    repo.git("branch", "-q", "-D", "work")
    c = clone(repo, "--depth", "1")
    c.git("fetch", "-q", "--depth", "1", "origin", "refs/pull/1/merge")
    c.git("checkout", "-q", "FETCH_HEAD")
    done = c.check_event("pull_request", pr_event(base, head))
    assert done.returncode == code, done.stdout + done.stderr


def test_missing_commit_is_an_error_not_a_pass(repo):
    event = pr_event(repo.git("rev-parse", "main"), "1234567890" * 4)
    assert repo.check_event("pull_request", event).returncode == 2


# ── Pre-commit hook ──────────────────────────────────────────────────────────

@pytest.fixture
def hooked(repo):
    """main has no guard; the branch work has it."""
    repo.commit({
        "scripts/check_raw_recordings.py": SCRIPT.read_bytes(),
        **{f"scripts/git-hooks/{n}": (REPO / "scripts/git-hooks" / n).read_bytes()
           for n in ("pre-commit", "install.sh")}})
    return repo


def install(repo, **env):
    return subprocess.run(
        ["sh", "scripts/git-hooks/install.sh"], cwd=repo.path, env={**ENV, **env},
        capture_output=True, text=True)


@pytest.mark.parametrize("branch", ["work", "main"])
def test_hook_works_on_branches_with_and_without_the_script(hooked, branch):
    assert install(hooked).returncode == 0
    assert install(hooked).returncode == 0, "installing again must update, not fail"
    hooked.git("checkout", "-q", branch)
    hooked.commit({"a.txt": b"a"})
    (hooked.path / "x.dat").write_bytes(MCAP)
    hooked.git("add", "x.dat")
    (hooked.path / "x.dat").write_bytes(b"clean in the working tree only")
    with pytest.raises(subprocess.CalledProcessError) as blocked:
        hooked.git("commit", "-q", "-m", "bag")
    assert "REJECTED staged x.dat" in blocked.value.stdout + blocked.value.stderr


def test_install_refuses_a_shared_hooks_path(hooked, tmp_path):
    shared = tmp_path / "shared-hooks"
    shared.mkdir()
    config = tmp_path / "gitconfig"
    config.write_text(f"[core]\n\thooksPath = {shared}\n")
    done = install(hooked, GIT_CONFIG_GLOBAL=str(config))
    assert done.returncode == 1
    assert "core.hooksPath" in done.stderr
    assert list(shared.iterdir()) == []


def test_install_leaves_an_existing_hook_alone(hooked):
    hook = hooked.path / ".git" / "hooks" / "pre-commit"
    hook.parent.mkdir(exist_ok=True)
    hook.write_text("#!/bin/sh\nexit 0\n")
    done = install(hooked)
    assert done.returncode == 1
    assert "already exists" in done.stderr
    assert hook.read_text() == "#!/bin/sh\nexit 0\n"
