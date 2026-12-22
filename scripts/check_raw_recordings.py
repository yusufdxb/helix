#!/usr/bin/env python3
"""Reject raw robot recordings and unusually large files in new commits.

A recording that is added and later removed is still public, because it stays
in the history. So this looks at every file each new commit adds or changes,
not only at the final tree. Recordings are recognised by name, by file
signature (renamed files), and inside gzip, bzip2, xz, tar and zip files.

    check_raw_recordings.py --range origin/main..HEAD   commits not yet on main
    check_raw_recordings.py --staged                    the index (pre-commit)
    check_raw_recordings.py --ci                        a GitHub Actions event

Exit status: 0 clean, 1 rejected files, 2 the check could not run.
This prevents accidents. It does not stop someone who sets out to hide data.
"""
import argparse
import bz2
import gzip
import hashlib
import io
import json
import lzma
import os
import re
import subprocess
import sys
import tarfile
import zipfile

MAX_BYTES = 3 * 1024 * 1024  # the largest ordinary file on main is 2.1 MB
MAX_UNPACKED_BYTES = 64 * 1024 * 1024
MAX_DEPTH = 3
GITLINK = "160000"

# Recordings that were public before this check existed, by path and SHA-256.
# Whether they stay in the repository is under owner review. Do not add to this
# list: publish derived metrics instead of the recording. Keep an entry after its
# file is removed, because older commits still contain it.
ALLOWED = {
    # GO2 hardware capture, 2026-10-06
    "hardware_eval_20261006/bags/loaded_standing_observe/bag_0.db3":
        "6340e964ed69eac8aceb833464ac11b4f83686c93c4c47e6d750b871b7339b66",
    # Isaac Sim run, no robot data
    "results/sim_run_manual/bag/bag_0.mcap":
        "36bccf779663a683b67eee9da878990085742c805fb5dd2129a00c41169d555e",
}

RECORDING_NAME = re.compile(
    r"\.(db3|mcap|bag)"
    r"([.\-_](active|wal|shm|journal|zstd?|gz|bz2|xz|lz4|zip|7z|tar|tgz|part\w*|\d+|a[a-z]))*$",
    re.IGNORECASE)
RECORDING_SIGNATURES = (
    (b"\x89MCAP0\r\n", "MCAP recording"),
    (b"SQLite format 3\x00", "SQLite database (rosbag2 .db3)"),
    (b"#ROSBAG V", "ROS 1 bag"),
)
STREAMS = ((b"\x1f\x8b", gzip.open), (b"BZh", bz2.open), (b"\xfd7zXZ\x00", lzma.open))
OPAQUE_SIGNATURES = (
    (b"\x28\xb5\x2f\xfd", "zstd"),
    (b"\x04\x22\x4d\x18", "lz4"),
    (b"7z\xbc\xaf\x27\x1c", "7z"),
    (b"version https://git-lfs", "Git LFS pointer"),
)


class CannotCheck(Exception):
    """The check could not run, which must not look like a pass."""


def git(*args, stdin=None) -> bytes:
    done = subprocess.run(["git", *args], input=stdin, capture_output=True)
    if done.returncode != 0:
        raise CannotCheck(
            f"git {' '.join(args)}: {done.stderr.decode(errors='replace').strip()}")
    return done.stdout


# ── What is in a file ────────────────────────────────────────────────────────

def inspect_name(path: str):
    return "recording file name" if RECORDING_NAME.search(path) else None


def inspect_content(data: bytes, depth: int = 0):
    """Return why the content is rejected, or None."""
    for magic, kind in RECORDING_SIGNATURES:
        if data.startswith(magic):
            return kind
    for magic, kind in OPAQUE_SIGNATURES:
        if data.startswith(magic):
            return f"{kind} content cannot be inspected"
    try:
        for magic, opener in STREAMS:
            if data.startswith(magic):
                with opener(io.BytesIO(data)) as stream:
                    return _nested(_read_capped(stream), depth, "compressed file")
        if data[257:262] == b"ustar":
            return _inspect_tar(data, depth)
        if data.startswith(b"PK\x03\x04"):
            return _inspect_zip(data, depth)
    except Exception as exc:  # damaged data raises many types; all mean "unreadable"
        return f"archive cannot be inspected ({exc})"
    return None


def _read_capped(stream) -> bytes:
    data = stream.read(MAX_UNPACKED_BYTES + 1)
    if len(data) > MAX_UNPACKED_BYTES:
        raise ValueError("unpacks to more than 64 MB")
    return data


def _nested(data: bytes, depth: int, where: str):
    if depth >= MAX_DEPTH:
        return "archive nested too deeply to inspect"
    reason = inspect_content(data, depth + 1)
    return f"{reason}, inside {where}" if reason else None


def _inspect_tar(data: bytes, depth: int):
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:") as archive:
        for member in archive:
            if member.isfile():
                reason = inspect_name(member.name) or _nested(
                    _read_capped(archive.extractfile(member)), depth, "archive")
                if reason:
                    return f"{reason} ({member.name})"
    return None


def _inspect_zip(data: bytes, depth: int):
    budget = MAX_UNPACKED_BYTES
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        for member in archive.infolist():
            budget -= member.file_size
            if budget < 0:
                raise ValueError("unpacks to more than 64 MB")
            if member.is_dir():
                continue
            with archive.open(member) as stream:
                reason = inspect_name(member.filename) or _nested(
                    _read_capped(stream), depth, "archive")
            if reason:
                return f"{reason} ({member.filename})"
    return None


class BlobChecker:
    """Checks (path, blob) pairs; a blob's content is read once."""

    def __init__(self):
        self._content_reason = {}

    def reason(self, path: str, sha: str):
        if path in ALLOWED:
            if hashlib.sha256(git("cat-file", "blob", sha)).hexdigest() == ALLOWED[path]:
                return None
        reason = inspect_name(path)
        if reason:
            return reason
        if sha not in self._content_reason:
            self._content_reason[sha] = self._inspect_blob(sha)
        return self._content_reason[sha]

    @staticmethod
    def _inspect_blob(sha: str):
        size = int(git("cat-file", "-s", sha))
        if size > MAX_BYTES:
            return f"{size / 1e6:.1f} MB, over the {MAX_BYTES / 1e6:.1f} MB limit"
        return inspect_content(git("cat-file", "blob", sha))


# ── Which files are new ──────────────────────────────────────────────────────

def parse_raw(raw: bytes):
    """Parse `git diff --raw -z` output into {(path, blob)}."""
    fields = raw.split(b"\0")
    entries = set()
    for meta, path in zip(fields[0::2], fields[1::2]):
        _, mode, _, sha, _status = meta.decode().lstrip(":").split(" ")
        if mode != GITLINK:
            entries.add((os.fsdecode(path), sha))
    return entries


DIFF_OPTS = ("--raw", "-z", "--no-abbrev", "--no-renames", "--diff-filter=d")


def files_added_by(commit: str):
    """Files that differ from every parent, so a merge only owns its own edits."""
    parents = git("rev-list", "--parents", "-n", "1", commit).decode().split()[1:]
    if not parents:
        return parse_raw(git(
            "diff-tree", "-r", "--root", "--no-commit-id", *DIFF_OPTS, commit))
    return set.intersection(*(
        parse_raw(git("diff-tree", "-r", *DIFF_OPTS, p, commit)) for p in parents))


def exists(commit: str) -> bool:
    return subprocess.run(
        ["git", "cat-file", "-e", f"{commit}^{{commit}}"], capture_output=True).returncode == 0


def ensure_full_history() -> None:
    """In a shallow clone the oldest commit seems to add every file."""
    if git("rev-parse", "--is-shallow-repository").strip() == b"true":
        git("fetch", "--quiet", "--unshallow", "origin")


def check_commits(include: str, exclude) -> list:
    ensure_full_history()
    if not exists(include):
        raise CannotCheck(f"unknown commit {include}")
    revs = [include, "--not", *exclude] if exclude else [include]
    commits = git("rev-list", "--reverse", *revs).decode().split()
    print(f"checking {len(commits)} commit(s)")
    checker = BlobChecker()
    findings = []
    for commit in commits:
        for path, sha in sorted(files_added_by(commit)):
            reason = checker.reason(path, sha)
            if reason:
                findings.append((commit[:12], path, reason))
    return findings


def check_staged() -> list:
    checker = BlobChecker()
    entries = parse_raw(git("diff", "--cached", *DIFF_OPTS))
    reasons = ((path, checker.reason(path, sha)) for path, sha in sorted(entries))
    return [("staged", path, reason) for path, reason in reasons if reason]


def check_ci() -> list:
    """Check what a GitHub push or pull_request event adds."""
    ensure_full_history()
    with open(os.environ["GITHUB_EVENT_PATH"], encoding="utf-8") as f:
        event = json.load(f)
    if os.environ["GITHUB_EVENT_NAME"] == "pull_request":
        # For a fork the head commit is in this clone as a parent of the merge
        # commit that actions/checkout checks out.
        pr = event["pull_request"]
        base = [pr["base"]["sha"], f"origin/{pr['base']['ref']}"]
        return check_commits(pr["head"]["sha"], [b for b in base if exists(b)])

    if event.get("deleted"):
        print("branch deleted, nothing to check")
        return []
    default = event["repository"]["default_branch"]
    # A branch or tag is checked in full against the default branch, not only the
    # latest push, so it stays red until the recording is out of its history.
    # origin/<default> already holds a push to the default branch itself, so that
    # is compared with `before`, which may be gone after a force push. With
    # nothing to exclude, the whole history is checked.
    on_default = event["ref"] == f"refs/heads/{default}"
    known = event["before"] if on_default else f"origin/{default}"
    return check_commits(event["after"], [known] if exists(known) else [])


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--range", metavar="BASE..HEAD")
    mode.add_argument("--staged", action="store_true")
    mode.add_argument("--ci", action="store_true")
    args = parser.parse_args(argv)
    # Paths need not be valid UTF-8; escape what the terminal cannot show.
    sys.stdout.reconfigure(errors="backslashreplace")
    try:
        if args.staged:
            findings = check_staged()
        elif args.ci:
            findings = check_ci()
        else:
            base, sep, head = args.range.partition("..")
            if not (base and sep) or head.startswith("."):
                parser.error("--range takes BASE..HEAD")
            findings = check_commits(head or "HEAD", [base])
    except (CannotCheck, KeyError, OSError) as exc:
        print(f"cannot check for raw recordings: {exc!r}", file=sys.stderr)
        return 2
    for where, path, reason in findings:
        print(f"REJECTED {where} {path}: {reason}")
    if findings:
        print("\nRaw recordings and large files do not belong in this public repository.\n"
              "Deleting one in a later commit is not enough: remove it from the commit that\n"
              "added it. If it was pushed, tell the owner, because it is already public.")
        return 1
    print("no raw recordings or oversized files")
    return 0


if __name__ == "__main__":
    sys.exit(main())
