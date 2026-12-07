"""Estimating a run's result memory before it starts (ins_sim.gui.memory, #17)."""

import pytest

from ins_sim.config import default_trajectory_path
from ins_sim.gui import memory
from ins_sim.trajectory.kinematics import build_trajectory


@pytest.mark.parametrize("n_trials, n_samples, gb", [
    (50, 48_000, 0.29),          # the issue's table
    (1000, 48_000, 5.76),
    (1000, 480_000, 57.6),
])
def test_result_bytes_follow_the_issue_table(n_trials, n_samples, gb):
    assert memory.result_bytes(n_trials, n_samples) / 1e9 == pytest.approx(gb, rel=0.01)


@pytest.mark.parametrize("dt", [0.1, 0.5])
def test_mission_samples_match_a_full_build(dt):
    truth, _, _ = build_trajectory(str(default_trajectory_path()), tau_i=dt)
    estimate = memory.mission_samples(default_trajectory_path(), dt)
    assert estimate == pytest.approx(len(truth.t), rel=0.01)


def test_physical_memory_is_read():
    total = memory.physical_memory()
    assert total is not None and total > 2**30


def test_the_question_is_asked_above_half_of_the_memory():
    total = 16 * 10**9
    assert not memory.needs_confirmation(8 * 10**9, total)
    assert memory.needs_confirmation(8 * 10**9 + 1, total)
    assert not memory.needs_confirmation(10**15, None)
