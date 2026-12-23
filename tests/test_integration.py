import io
import re
import sys
import time
from types import SimpleNamespace

import numpy as np

from ins_sim.trajectory.spline import NEDSplinePath
from ins_sim.config.checks import read_mission_text
from ins_sim.evaluation.covariance import error_budget
from ins_sim.trajectory.kinematics import TruthTrajectory, build_trajectory_from_config
from ins_sim.sensors.imu import IMUSpec

import main as main_module


def _tiny_truth():
    """~10s synthetic trajectory -- fast stand-in for the full BQN scenario
    (measured at >12s just to build), used to exercise main.py's pipeline
    wiring (truth -> noisy IMU -> strapdown -> Monte Carlo -> envelope)
    without depending on BQN-specific YAML content or phase-helper geometry
    (those are covered separately in tests/trajectory/test_trajectory.py)."""
    waypoints = np.array([
        [0.0, 0.0, 0.0],
        [1000.0, 500.0, -50.0],
        [3000.0, 1500.0, -100.0],
        [5000.0, 2000.0, -100.0],
    ])
    path = NEDSplinePath(waypoints)
    return TruthTrajectory.from_spline(path, speed=500.0, tau_i=0.1)   # ~10.8 s of flight


def test_pipeline_via_main_functions_runs_fast_and_consistently():
    truth = _tiny_truth()
    assert truth.t[-1] < 15.0   # confirms this really is a short trajectory

    spec = IMUSpec()  # default nav-grade spec

    t0 = time.time()

    zero_err, _ = main_module.run_self_consistency_check(truth, truth.tau_i)
    # The truth IMU outputs are the exact inverse of the mechanization, so
    # feeding them back reproduces the truth to numerical precision.
    assert zero_err.max() < 1e-6

    n_trials = 2
    mc, r95 = main_module.simulate(truth, spec, n_trials=n_trials, seed=0)

    elapsed = time.time() - t0

    M = len(truth.t)
    assert mc.est_r_lb_l.shape == (n_trials, M, 3)
    assert mc.est_euler_nb.shape == (n_trials, M, 3)
    assert mc.est_L_b.shape == (n_trials, M)
    assert mc.est_lambda_b.shape == (n_trials, M)
    assert mc.est_h_b.shape == (n_trials, M)
    assert mc.delta_psi_nb_n.shape == (n_trials, M, 3)
    assert r95.shape == (M,)

    assert np.all(np.isfinite(mc.est_r_lb_l))
    assert np.all(np.isfinite(mc.delta_psi_nb_n))
    assert np.all(r95 >= 0.0)

    # Generous headroom over the measured ~0.3s cost for this scenario size.
    assert elapsed < 10.0


def test_cli_parses_the_mechanization_and_oversampling():
    args = main_module.parse_args([])
    assert args.mechanization == "basic" and args.oversample is None
    args = main_module.parse_args(["--mechanization", "precision", "--oversample", "10"])
    assert args.mechanization == "precision" and args.oversample == 10


_LANDING_MISSION = """format: 2
simulation_time: {dt_s: 1.0}
start:
  airborne: {lat_deg: 18.5, lon_deg: -67.4, alt_ft: 2000, heading_deg: 80, speed_kt: 160}
phases:
  - type: landing
    label: Pista \u6ed1
    site: {lat_deg: 18.5, lon_deg: -67.1, elevation_ft: 200, heading_deg: 80}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 120}
"""


def test_main_prints_each_landing_on_any_console(monkeypatch):
    truth = build_trajectory_from_config(read_mission_text(_LANDING_MISSION)).truth
    spec = IMUSpec()
    mc, _ = main_module.simulate(truth, spec, n_trials=3)
    result = SimpleNamespace(truth=truth, **mc._asdict(), budget=error_budget(truth, spec))

    out = io.TextIOWrapper(io.BytesIO(), encoding="cp1252")     # as when redirected on Windows
    monkeypatch.setattr(sys, "stdout", out)
    main_module.print_landings(result)
    out.flush()
    heading, line = out.buffer.getvalue().decode("cp1252").splitlines()
    assert heading.startswith("Landings: P(success)")
    assert re.fullmatch(r"  Pista \? +[<>]?\d+% \([<>]?\d+% to [<>]?\d+%\), predicted [<>]?\d+%",
                        line)


def test_main_prints_nothing_without_landings(capsys):
    main_module.print_landings(SimpleNamespace(truth=_tiny_truth()))
    assert capsys.readouterr().out == ""
