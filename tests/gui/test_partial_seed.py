"""Finishing a cancelled run keeps the seed its trials were drawn with (#22).

Skipped without PySide6.
"""

import pytest

pytest.importorskip("PySide6.QtCore")

from ins_sim.gui.workers import PartialRun, SimulationWorker  # noqa: E402


def test_the_finishing_worker_takes_the_partial_runs_seed():
    partial = PartialRun(truth=None, spec=None, mc=None, n_done=2, n_requested=5,
                         config={}, elapsed_s=1.0, seed=7)
    assert SimulationWorker({}, partial=partial)._seed == 7
    assert SimulationWorker({}, seed=7)._seed == 7
    assert SimulationWorker({})._seed == 42
