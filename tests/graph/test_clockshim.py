"""The clock emulation itself: every absolute wall-clock wait must follow the shifted clock.

An uncovered call fails at once after a step back, which looks like a fault in the middleware.
"""

import os
import subprocess

import pytest
from conftest import HERE


def waits(tmp_path, clock, *args):
    exe = tmp_path / "shimcheck"
    subprocess.run(["gcc", "-o", exe, HERE / "shimcheck.c", "-lpthread"], check=True)
    out = subprocess.run([exe, *args], env={**os.environ, **clock.env}, capture_output=True, text=True, check=True, timeout=60)
    times = [float(x) for x in out.stdout.split()]
    assert len(times) == 6
    return times


@pytest.mark.parametrize("offset", [0, -300, 300])
def test_waits_use_the_shifted_clock(tmp_path, wall_clock, offset):
    wall_clock.step(offset)
    assert all(0.19 < t < 1.0 for t in waits(tmp_path, wall_clock)), offset


def test_a_step_during_a_wait_moves_its_end(tmp_path, wall_clock):
    """As with the real clock: a step back lengthens the wait by its size, a step forward ends it."""
    assert all(1.15 < t < 2.0 for t in waits(tmp_path, wall_clock, "-1"))
    assert all(0.09 < t < 0.19 for t in waits(tmp_path, wall_clock, "300"))
