import operator
from dataclasses import replace
from functools import reduce

import numpy as np
import pytest

from ins_sim.evaluation.covariance import (ERROR_SOURCES, covariance_analysis,
                                           error_budget, gaussian_cep)
from ins_sim.sensors.baro import BaroSpec
from ins_sim.sensors.imu import IMUSpec
from ins_sim.trajectory.kinematics import TruthTrajectory
from ins_sim.trajectory.spline import NEDSplinePath

ZERO_SENSORS = dict(gyro_arw=0.0, gyro_bias_instability=0.0, gyro_br_std=0.0,
                    accel_vrw=0.0, accel_bias_instability=0.0, accel_br_std=0.0)


@pytest.fixture(scope="module")
def truth():
    path = NEDSplinePath([[0.0, 0.0, 0.0], [20000.0, 5000.0, -500.0], [40000.0, 0.0, -800.0]])
    return TruthTrajectory.from_spline(path, speed=200.0, tau_i=0.5)


def test_gaussian_cep_matches_a_sampled_distribution():
    rng = np.random.default_rng(0)
    cov = np.array([[400.0, 150.0], [150.0, 100.0]])
    xy = rng.multivariate_normal([0.0, 0.0], cov, size=400_000)
    sampled = np.median(np.hypot(xy[:, 0], xy[:, 1]))
    assert gaussian_cep(cov[0, 0], cov[1, 1], cov[0, 1]) == pytest.approx(sampled, rel=5e-3)


def test_gaussian_cep_is_zero_without_spread():
    assert gaussian_cep(0.0, 0.0, 0.0) == 0.0


def test_the_sources_add_up_to_the_total(truth):
    spec = IMUSpec(gyro_sf_std=5e-6, accel_ma_std=5e-5, align_heading_std=7e-4,
                   baro=BaroSpec(bias_std=10.0, noise_density=0.1))
    budget = error_budget(truth, spec)
    assert list(budget.by_source) == list(ERROR_SOURCES)
    summed = reduce(operator.add, budget.by_source.values())
    np.testing.assert_allclose(summed.var, budget.total.var, rtol=1e-12)
    np.testing.assert_allclose(summed.cov_delta_r_eb_n, budget.total.cov_delta_r_eb_n,
                               rtol=1e-9, atol=1e-12)
    np.testing.assert_allclose(budget.total.var,
                               covariance_analysis(truth, spec).var, rtol=1e-12)


def test_an_error_free_imu_predicts_no_error(truth):
    cov = covariance_analysis(truth, IMUSpec(**ZERO_SENSORS))
    assert np.all(cov.var == 0.0)
    assert np.all(cov.cep == 0.0)


def test_only_the_error_source_that_is_on_contributes(truth):
    budget = error_budget(truth, IMUSpec(**{**ZERO_SENSORS, "gyro_br_std": 1e-7}))
    for name, part in budget.by_source.items():
        assert (part.var[-1].max() > 0.0) == (name == "Gyro biases")


def test_the_position_covariance_has_the_down_terms_and_signs():
    """Accelerometer scale factors on a steep climb: the closed form, 0.5·t² times the acceleration."""
    slope, heading = np.radians(20.0), np.radians(40.0)   # off north, for both Down terms
    path = NEDSplinePath([[0.0, 0.0, 0.0],
                          [6000.0 * np.cos(slope) * np.cos(heading),
                           6000.0 * np.cos(slope) * np.sin(heading), -6000.0 * np.sin(slope)]])
    truth = TruthTrajectory.from_spline(path, speed=200.0, tau_i=0.1)
    sf = 1e-4
    cov = covariance_analysis(truth, IMUSpec(**ZERO_SENSORS, accel_sf_std=sf), baro_aiding=False)
    C, f = truth.C_b_n[0].as_matrix(), truth.f_ib_b[0]
    k = -3                                                # the spline's last sample stops dead
    J = 0.5 * cov.t[k] ** 2 * C * f                       # error per unit scale factor, by axis
    expected = sf ** 2 * J @ J.T
    P = cov.cov_delta_r_eb_n
    assert P.shape == (len(cov.t), 3, 3)
    assert np.abs(expected[:2, 2]).min() > 0.1 * expected.max()     # both worth checking
    np.testing.assert_allclose(P[k], expected, atol=0.01 * expected.max())
    np.testing.assert_array_equal(P[k], P[k].T)
    np.testing.assert_array_equal(np.diagonal(P, axis1=1, axis2=2), cov.var[:, 6:9])


def test_the_initial_spread_is_the_alignment_spread(truth):
    spec = IMUSpec(**ZERO_SENSORS, align_tilt_std=1e-5, align_heading_std=7e-4)
    cov = covariance_analysis(truth, spec)
    np.testing.assert_allclose(cov.sigma_delta_psi_nb_n[0], [1e-5, 1e-5, 7e-4])


def test_the_step_sets_the_prediction_times(truth):
    """Every step from the start, then the truth's end: the last step may be shorter."""
    step = 7.0
    cov = covariance_analysis(truth, IMUSpec(), step_s=step)
    assert truth.t[-1] % step != 0.0                     # the end is not on the grid
    np.testing.assert_allclose(np.diff(cov.t)[:-1], step)
    assert 0.0 < cov.t[-1] - cov.t[-2] < step
    assert cov.t[-1] == truth.t[-1]


def test_a_flight_shorter_than_one_step_is_still_propagated():
    path = NEDSplinePath([[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]])
    short = TruthTrajectory.from_spline(path, speed=200.0, tau_i=0.1)
    cov = covariance_analysis(short, IMUSpec(**{**ZERO_SENSORS, "accel_br_std": 1e-3}))
    np.testing.assert_allclose(cov.t, [0.0, short.t[-1]])
    assert cov.sigma_delta_r_eb_n[-1, 0] > 0.0


@pytest.mark.parametrize("tau", [1.0, 5.0])
def test_a_gauss_markov_bias_stays_stationary_for_any_step(truth, tau):
    """A step as long as the correlation time must not inflate the bias's
    variance: the free-inertial velocity error it causes must not depend
    on the step."""
    spec = IMUSpec(**{**ZERO_SENSORS, "accel_bias_instability": 1e-3, "accel_bias_tau": tau})
    fine = covariance_analysis(truth, spec, baro_aiding=False, step_s=0.5)
    coarse = covariance_analysis(truth, spec, baro_aiding=False, step_s=tau)
    k = np.searchsorted(fine.t, coarse.t)
    np.testing.assert_allclose(coarse.var[1:, 3], fine.var[k[1:], 3], rtol=0.01)


def test_without_baro_aiding_an_accelerometer_bias_grows_the_height_error(truth):
    """Free-inertial, a vertical accelerometer bias b gives a height error of
    about b·t²/2 (the gravity feedback adds a few percent in this time);
    the barometer holds it far below that."""
    b = 1e-4
    spec = IMUSpec(**{**ZERO_SENSORS, "accel_br_std": b})
    free = covariance_analysis(truth, spec, baro_aiding=False)
    aided = covariance_analysis(truth, spec)
    t = free.t[-1]
    # The body is close to level, so the vertical axis sees about one axis's bias.
    assert free.sigma_delta_r_eb_n[-1, 2] == pytest.approx(0.5 * b * t**2, rel=0.1)
    assert aided.sigma_delta_r_eb_n[-1, 2] < free.sigma_delta_r_eb_n[-1, 2] / 5


def test_an_ideal_barometer_contributes_nothing(truth):
    budget = error_budget(truth, replace(IMUSpec(), baro=BaroSpec()))
    assert np.all(budget.by_source["Barometer"].var == 0.0)
