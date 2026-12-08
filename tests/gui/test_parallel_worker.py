"""The app's worker gives the same results with parallel trials (#14).

Runs `SimulationWorker` directly, without a window: once serially, and once
with the parallel threshold lowered so that a short run uses worker
processes and runs the covariance analysis alongside them.
Skipped without PySide6.
"""

import numpy as np
import pytest

pytest.importorskip("PySide6.QtCore")

from ins_sim.config import default_imu_spec_path, default_trajectory_path  # noqa: E402
from ins_sim.evaluation import monte_carlo  # noqa: E402
from ins_sim.gui.workers import SimulationWorker  # noqa: E402

CONFIG = {"trajectory_path": str(default_trajectory_path()),
          "imu_spec_path": str(default_imu_spec_path()),
          "n_iterations": 3, "dt_s": 5.0, "baro_aiding": True}


def _run():
    worker = SimulationWorker(dict(CONFIG))
    results, errors, log = [], [], []
    worker.simulation_finished.connect(results.append)
    worker.error_occurred.connect(errors.append)
    worker.log_message.connect(log.append)
    worker.run()
    assert errors == []
    return results[0], log


def test_parallel_worker_matches_the_serial_worker(monkeypatch, recwarn):
    serial, serial_log = _run()
    monkeypatch.setattr(monte_carlo, "PARALLEL_MIN_SAMPLES", 0)
    parallel, parallel_log = _run()

    # Both pools (trials and covariance) start workers by spawn: on Linux,
    # forking this multi-threaded process warns and can deadlock (#124).
    assert not [w for w in recwarn if "fork()" in str(w.message)]

    assert not any("processes" in line for line in serial_log)
    assert any("covariance analysis alongside" in line for line in parallel_log)
    for name in ("est_r_lb_l", "est_euler_nb", "est_L_b", "est_lambda_b",
                 "est_v_eb_n", "est_h_b", "delta_psi_nb_n", "r95"):
        np.testing.assert_array_equal(getattr(parallel, name), getattr(serial, name))
    np.testing.assert_array_equal(parallel.budget.total.cep, serial.budget.total.cep)


def test_workers_are_spawned_on_every_platform():
    assert monte_carlo.WORKER_CONTEXT.get_start_method() == "spawn"
