import numpy as np
import pytest

from ins_sim.evaluation.covariance import covariance_analysis, error_budget
from ins_sim.evaluation.errors import position_error
from ins_sim.evaluation.monte_carlo import percentile_envelope, run_monte_carlo
from ins_sim.sensors.baro import BaroSpec
from ins_sim.sensors.imu import IMUSpec, draw_initial_misalignment
from ins_sim.trajectory.kinematics import TruthTrajectory
from ins_sim.trajectory.spline import NEDSplinePath

ZERO_SENSORS = dict(gyro_arw=0.0, gyro_bias_instability=0.0, gyro_br_std=0.0,
                    accel_vrw=0.0, accel_bias_instability=0.0, accel_br_std=0.0)


def _short_truth():
    path = NEDSplinePath([[0.0, 0.0, 0.0], [2000.0, 800.0, -50.0], [4000.0, 1000.0, -80.0]])
    return TruthTrajectory.from_spline(path, speed=200.0, tau_i=0.1)


def test_the_mechanization_reaches_the_navigator():
    """On an integrating IMU's outputs the precision update is much closer to the truth."""
    path = NEDSplinePath([[0.0, 0.0, 0.0], [2000.0, 800.0, -50.0], [4000.0, 1000.0, -80.0]])
    truth = TruthTrajectory.from_spline(path, speed=200.0, tau_i=0.5, oversample=20)
    spec = IMUSpec(**ZERO_SENSORS, align_tilt_std=0.0, align_heading_std=0.0)
    horizontal = {}
    for mech in ("basic", "precision"):
        mc = run_monte_carlo(truth, spec, n_trials=1, seed=0, mechanization=mech)
        delta_r = position_error(mc.est_L_b, mc.est_lambda_b, mc.est_h_b,
                                 truth.L_b, truth.lambda_b, truth.h_b)
        horizontal[mech] = np.hypot(delta_r[..., 0], delta_r[..., 1]).max()
    assert horizontal["precision"] < horizontal["basic"] / 20


def test_initial_attitude_error_is_the_alignment_draw_of_each_trial():
    """Trial i's alignment error comes from its own alignment stream."""
    truth = _short_truth()
    spec = IMUSpec(**ZERO_SENSORS, align_tilt_std=1e-4, align_heading_std=1e-3)
    mc = run_monte_carlo(truth, spec, n_trials=4, seed=11)

    trial_rngs = np.random.default_rng(11).spawn(4)
    for i, trial_rng in enumerate(trial_rngs):
        rng_alignment, _, _ = trial_rng.spawn(3)
        expected = draw_initial_misalignment(spec, rng_alignment)
        np.testing.assert_allclose(mc.delta_psi_nb_n[i, 0], expected, atol=1e-12)


def test_alignment_errors_do_not_depend_on_the_imu_spec():
    """Common random numbers: changing sensor errors leaves alignment draws alone."""
    truth = _short_truth()
    quiet = IMUSpec(**ZERO_SENSORS, align_tilt_std=1e-4, align_heading_std=1e-3)
    noisy = IMUSpec(align_tilt_std=1e-4, align_heading_std=1e-3)   # default sensor errors
    a = run_monte_carlo(truth, quiet, n_trials=3, seed=5)
    b = run_monte_carlo(truth, noisy, n_trials=3, seed=5)
    np.testing.assert_array_equal(a.delta_psi_nb_n[:, 0], b.delta_psi_nb_n[:, 0])


def test_zero_errors_reproduce_the_truth():
    truth = _short_truth()
    mc = run_monte_carlo(truth, IMUSpec(**ZERO_SENSORS), n_trials=2, seed=0)
    delta_r = position_error(mc.est_L_b, mc.est_lambda_b, mc.est_h_b,
                             truth.L_b, truth.lambda_b, truth.h_b)
    assert np.abs(mc.delta_psi_nb_n).max() < 1e-9
    assert np.abs(delta_r).max() < 1e-6


def test_trial_draws_do_not_depend_on_the_number_of_trials():
    truth = _short_truth()
    spec = IMUSpec(align_tilt_std=1e-4, align_heading_std=1e-3)
    two = run_monte_carlo(truth, spec, n_trials=2, seed=3)
    four = run_monte_carlo(truth, spec, n_trials=4, seed=3)
    np.testing.assert_array_equal(two.est_L_b, four.est_L_b[:2])


def test_should_stop_returns_the_completed_trials():
    """A run stopped after 2 trials equals the first 2 trials of a full run."""
    truth = _short_truth()
    done = []
    stopped = run_monte_carlo(truth, IMUSpec(), n_trials=4, seed=3,
                              progress_callback=lambda n, _: done.append(n),
                              should_stop=lambda: len(done) >= 2)
    full = run_monte_carlo(truth, IMUSpec(), n_trials=4, seed=3)
    assert done == [1, 2]
    for got, want in zip(stopped, full):
        assert got.shape[0] == 2
        np.testing.assert_array_equal(got, want[:2])


def test_should_stop_before_the_first_trial_returns_no_trials():
    truth = _short_truth()
    mc = run_monte_carlo(truth, IMUSpec(), n_trials=3, should_stop=lambda: True)
    assert all(field.shape[0] == 0 for field in mc)


def test_percentile_envelope_of_known_errors():
    # Trials with 3D error magnitudes 1..5 m at every sample.
    mags = np.arange(1.0, 6.0)
    delta_r = np.zeros((5, 4, 3))
    delta_r[:, :, 0] = mags[:, None]
    np.testing.assert_allclose(percentile_envelope(delta_r, q=50), 3.0)
    np.testing.assert_allclose(percentile_envelope(delta_r, q=100), 5.0)
    assert percentile_envelope(delta_r).shape == (4,)


def test_barometer_errors_reach_the_height_only_through_the_aiding():
    truth = _short_truth()
    ideal = run_monte_carlo(truth, IMUSpec(**ZERO_SENSORS), n_trials=2, seed=4)
    biased = run_monte_carlo(truth, IMUSpec(**ZERO_SENSORS, baro=BaroSpec(bias_std=10.0)),
                             n_trials=2, seed=4)
    assert np.abs(ideal.est_h_b - truth.h_b).max() < 1e-6
    # The loop pulls the height towards the biased barometer.
    assert np.abs(biased.est_h_b - truth.h_b).max() > 0.5
    # Free-inertial runs ignore the barometer altogether.
    free = [run_monte_carlo(truth, IMUSpec(**ZERO_SENSORS, baro=baro), n_trials=2,
                            seed=4, baro_aiding=False)
            for baro in (None, BaroSpec(bias_std=10.0))]
    np.testing.assert_array_equal(free[0].est_h_b, free[1].est_h_b)


def test_barometer_errors_do_not_change_the_other_draws():
    """Common random numbers: the barometer draws from its own stream."""
    truth = _short_truth()
    spec = IMUSpec(align_tilt_std=1e-4, align_heading_std=1e-3)
    a = run_monte_carlo(truth, spec, n_trials=2, seed=6)
    spec.baro = BaroSpec(bias_std=10.0, noise_density=0.1)
    b = run_monte_carlo(truth, spec, n_trials=2, seed=6)
    np.testing.assert_array_equal(a.delta_psi_nb_n[:, 0], b.delta_psi_nb_n[:, 0])
    assert not np.array_equal(a.est_h_b, b.est_h_b)


@pytest.mark.parametrize("baro_aiding", [True, False])
def test_result_shapes(baro_aiding):
    truth = _short_truth()
    mc = run_monte_carlo(truth, IMUSpec(), n_trials=2, seed=1, baro_aiding=baro_aiding)
    M = len(truth.t)
    assert mc.est_h_b.shape == (2, M)
    assert mc.delta_psi_nb_n.shape == (2, M, 3)
    assert np.all(np.isfinite(mc.delta_psi_nb_n))


def test_parallel_trials_equal_serial_trials():
    """Worker processes give exactly the serial results, and report every trial (#14)."""
    truth = _short_truth()
    progress = []
    serial = run_monte_carlo(truth, IMUSpec(), n_trials=6, seed=5, n_workers=1)
    parallel = run_monte_carlo(truth, IMUSpec(), n_trials=6, seed=5, n_workers=4,
                               progress_callback=lambda n, total: progress.append((n, total)))
    assert progress == [(n, 6) for n in range(1, 7)]
    for got, want in zip(parallel, serial):
        np.testing.assert_array_equal(got, want)


def test_parallel_stop_returns_only_completed_trials():
    """A stop starts no further trial; each returned trial is a full-run trial."""
    truth = _short_truth()
    done = []
    stopped = run_monte_carlo(truth, IMUSpec(), n_trials=12, seed=6, n_workers=2,
                              progress_callback=lambda n, _: done.append(n),
                              should_stop=lambda: len(done) >= 1)
    full = run_monte_carlo(truth, IMUSpec(), n_trials=12, seed=6)
    n_done = stopped.est_L_b.shape[0]
    # Only the 2 trials in flight when the stop came can finish: no queued
    # trial starts afterwards.
    assert 1 <= n_done <= 2 and done[-1] == n_done
    for got, want in zip(stopped, full):
        assert got.shape[0] == n_done
        for trial in got:                       # each one equals some full-run trial
            assert any(np.array_equal(trial, row) for row in want)


def test_worker_processes_run_below_normal_priority():
    """Parallel trials leave the CPU to the app's window when it needs it (#14)."""
    import sys
    from concurrent.futures import ProcessPoolExecutor
    from ins_sim.evaluation.monte_carlo import lower_process_priority
    with ProcessPoolExecutor(1, initializer=lower_process_priority) as pool:
        priority = pool.submit(_own_priority).result()
    if sys.platform == "win32":
        assert priority == 0x4000            # BELOW_NORMAL_PRIORITY_CLASS
    else:
        assert priority > _own_priority()    # a higher nice value


def _own_priority():
    import os
    import sys
    if sys.platform == "win32":
        import ctypes
        from ctypes import wintypes
        kernel32 = ctypes.WinDLL("kernel32")
        kernel32.GetCurrentProcess.restype = wintypes.HANDLE
        kernel32.GetPriorityClass.argtypes = (wintypes.HANDLE,)
        return kernel32.GetPriorityClass(kernel32.GetCurrentProcess())
    return os.nice(0)


def test_worker_count_respects_the_windows_limit(monkeypatch):
    """ProcessPoolExecutor accepts at most 61 workers on Windows (#14)."""
    import sys
    from ins_sim.evaluation import monte_carlo
    monkeypatch.setattr(monte_carlo.os, "cpu_count", lambda: 128)
    expected = 61 if sys.platform == "win32" else 128
    assert monte_carlo.choose_n_workers(1000, 10_000) == expected


@pytest.mark.parametrize("analysis", [lambda truth: run_monte_carlo(truth, IMUSpec(), n_trials=1),
                                      lambda truth: covariance_analysis(truth, IMUSpec()),
                                      lambda truth: error_budget(truth, IMUSpec())])
def test_a_truth_in_wander_axes_is_refused(analysis):
    path = NEDSplinePath([[0.0, 0.0, 0.0], [3000.0, 1000.0, -50.0]])
    truth = TruthTrajectory.from_spline(path, speed=150.0, tau_i=0.1, nav_frame="wander")
    with pytest.raises(ValueError, match="doesn't support a truth in wander axes yet"):
        analysis(truth)
