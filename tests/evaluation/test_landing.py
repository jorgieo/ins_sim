"""The landing assessment: the gate, the angles seen from the aim point, and the success share."""

import numpy as np
import pytest
from scipy.special import ndtr

from ins_sim.config.checks import read_mission_text
from ins_sim.core.earth_model import wgs84_radii
from ins_sim.evaluation.covariance import CovarianceResult
from ins_sim.evaluation.landing import (_angle_jacobian, approach_angles, landing_assessment,
                                        landing_prediction, wilson_interval)
from ins_sim.evaluation.monte_carlo import MonteCarloResult
from ins_sim.trajectory.kinematics import (LandingGate, _landing_gates, _last_crossing,
                                           _rhumb_line, build_trajectory_from_config)

FT = 0.3048
SITE = (18.49, -67.13, 80.0, 237.0)     # lat_deg, lon_deg, heading_deg, elevation_ft

# Two landings on the same site, with different gates and touchdowns. The
# first is entered over the threshold, flying out along the approach, so it
# passes the gate's distance on the way out too.
MISSION = """format: 2
simulation_time: {dt_s: 0.1}
start:
  airborne: {lat_deg: 18.49, lon_deg: -67.13, alt_ft: 2000, heading_deg: 260, speed_kt: 160}
phases:
  - type: landing
    label: First
    site: {lat_deg: 18.49, lon_deg: -67.13, elevation_ft: 237, heading_deg: 80}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 125}
    after_touchdown: touch_and_go
  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}
  - {type: climb, pitch_deg: 8, speed_kt: 160, to_altitude_ft: 2000}
  - type: landing
    site: {lat_deg: 18.49, lon_deg: -67.13, elevation_ft: 237, heading_deg: 80}
    approach: {speed_kt: 140, glide_path_deg: 3.5, threshold_crossing_height_ft: 60}
    touchdown: {speed_kt: 125, distance_m: 420}
    assess: {decision_height_ft: 300, azimuth_limit_deg: 1.5, elevation_limit_deg: 0.5}
    after_touchdown: end
"""
# (phase, label, decision height [ft], crossing height [ft], glide path, limits [deg])
# The first landing's azimuth limit is a localizer's, for an assumed 10,000 ft
# runway: 106.68 m x (3352.8 + 872.4) / 3352.8 = 134.44 m, seen from 1163.2 m.
EXPECTED = [(0, "First", 200.0, 50.0, 3.0, 6.593, 0.7), (3, None, 300.0, 60.0, 3.5, 1.5, 0.5)]


@pytest.fixture(scope="module")
def truth():
    return build_trajectory_from_config(read_mission_text(MISSION), tau_i=0.1).truth


def _gate(heading_deg=0.0, distance=1000.0, glide_deg=3.0, az_deg=2.5, el_deg=0.7):
    return LandingGate(phase=0, label=None, t=0.0, heading=np.radians(heading_deg),
                       distance=distance, height=distance * np.tan(np.radians(glide_deg)),
                       azimuth_limit=np.radians(az_deg), elevation_limit=np.radians(el_deg))


def _trials(truth, errors):
    """A Monte Carlo result whose trials are off the truth by constant NED errors [m]."""
    errors = np.asarray(errors, dtype=float).reshape(-1, 3)
    R_N, R_E = wgs84_radii(truth.L_b)
    unused = np.zeros((len(errors), 0, 3))
    return MonteCarloResult(
        est_r_lb_l=unused, est_euler_nb=unused, est_v_eb_n=unused, delta_psi_nb_n=unused,
        est_L_b=truth.L_b + errors[:, :1] / (R_N + truth.h_b),
        est_lambda_b=truth.lambda_b + errors[:, 1:2] / ((R_E + truth.h_b) * np.cos(truth.L_b)),
        est_h_b=truth.h_b - errors[:, 2:])


@pytest.mark.parametrize("tau_i, oversample", [(0.1, None), (1.0, None), (1.0, 10)])
def test_the_truth_passes_each_gate_when_the_gate_says(tau_i, oversample):
    truth = build_trajectory_from_config(read_mission_text(MISSION), tau_i=tau_i,
                                         oversample=oversample).truth
    lat, lon, hdg, elev_ft = SITE
    assert len(truth.landings) == len(EXPECTED)
    for gate, (phase, label, dh_ft, tch_ft, glide_deg, az, el) in zip(truth.landings, EXPECTED):
        assert (gate.phase, gate.label) == (phase, label)
        assert np.degrees([gate.heading, gate.azimuth_limit, gate.elevation_limit]
                          ) == pytest.approx([hdg, az, el], abs=1e-3)
        # The gate and the aim point are both on the glide path
        tan_gamma = np.tan(np.radians(glide_deg))
        assert gate.height == pytest.approx(dh_ft * FT)
        assert gate.distance == pytest.approx(dh_ft * FT / tan_gamma)
        # The truth is there then: on the centreline, at the decision height
        L_b, lambda_b, h_b = (np.interp(gate.t, truth.t, x)
                              for x in (truth.L_b, truth.lambda_b, truth.h_b))
        bearing, dist = _rhumb_line(np.degrees(L_b), np.degrees(lambda_b), lat, lon, h_b)
        assert dist == pytest.approx((dh_ft - tch_ft) * FT / tan_gamma, abs=0.5)
        assert bearing == pytest.approx(hdg, abs=0.1)
        assert h_b == pytest.approx((elev_ft + dh_ft) * FT, abs=0.5)
    assert truth.landings[0].t < truth.landings[1].t


def _gates(where, defaults="", assess=""):
    """The gates of two landings, the second with an `assess` of its own."""
    first, second = MISSION.split("  - {type: takeoff")
    site = "site: {lat_deg: 18.49, lon_deg: -67.13, elevation_ft: 237, heading_deg: 80}"
    text = first.replace(site, where) + "  - {type: takeoff" + second.replace(
        "assess: {decision_height_ft: 300, azimuth_limit_deg: 1.5, elevation_limit_deg: 0.5}",
        assess)
    cfg = read_mission_text(text + defaults)
    # The limits don't depend on the flight, so any truth will do.
    truth = build_trajectory_from_config(read_mission_text(MISSION), tau_i=1.0).truth
    return _landing_gates(cfg, truth, phase_first=[0, 0, 0, 0])


# By hand: antenna = length + 1000 ft from the threshold; half-width there
# 106.68 m, or tan 3 deg x the antenna's distance if that is less; widened to
# the gate, 872.4 m before the threshold, and seen from 1163.2 m.
@pytest.mark.parametrize("where, half_width_m, limit_deg", [
    ('runway: {airport: TJBQ, runway: "08"}', 130.72, 6.412),      # 11,702 ft
    ('runway: {airport: K00M, runway: "16"}', 109.61, 5.383),      # 3,000 ft: held to 3 deg
    ('runway: {airport: "US-0219", runway: "lower"}', 134.44, 6.593),   # none: as 10,000 ft
    ("site: {lat_deg: 18.49, lon_deg: -67.13, elevation_ft: 237, heading_deg: 80, "
     "length_ft: 3000}", 134.44, 6.593)])                          # a site has no length
def test_the_default_azimuth_limit_is_the_localizers_width(where, half_width_m, limit_deg):
    gate = _gates(where)[0]
    assert gate.distance * np.tan(gate.azimuth_limit) == pytest.approx(half_width_m, abs=0.01)
    assert np.degrees(gate.azimuth_limit) == pytest.approx(limit_deg, abs=1e-3)


def test_the_missions_defaults_apply_where_a_landing_gives_no_limit():
    site = "site: {lat_deg: 18.49, lon_deg: -67.13, elevation_ft: 237, heading_deg: 80}"
    first, second = _gates(
        site, "defaults: {decision_height_ft: 250, azimuth_limit_deg: 4, elevation_limit_deg: 1}\n",
        "assess: {azimuth_limit_deg: 3}")
    assert np.degrees([first.azimuth_limit, first.elevation_limit]) == pytest.approx([4, 1])
    assert np.degrees([second.azimuth_limit, second.elevation_limit]) == pytest.approx([3, 1])
    assert first.height == second.height == pytest.approx(250 * FT)


@pytest.mark.parametrize("label, expected", [
    ('"   "', None), ('"Full\\n  stop "', "Full stop")])
def test_a_gate_label_is_on_one_line_and_never_blank(label, expected):
    config = read_mission_text(MISSION.replace("label: First", f"label: {label}"))
    truth = build_trajectory_from_config(config, tau_i=1.0).truth
    assert [gate.label for gate in truth.landings] == [expected, None]


@pytest.mark.parametrize("x, expected", [
    ([0.0, 9.0, 3.0, 8.0, 4.0, 0.0], 3.75),     # the last way down, not the first
    ([9.0, 5.0, 5.0, 1.0], 2.0),                # samples at the level itself
    ([1.0, 4.0, 4.0, 0.0], 1.0),                # never reached, and flat at its closest
    ([9.0, 8.0], 1.0),                          # ends before reaching it
    ([9.0], 0.0), ([1.0], 0.0)])                # a single sample
def test_the_last_crossing_is_always_a_place_on_the_track(x, expected):
    assert _last_crossing(np.array(x), 5.0) == pytest.approx(expected)


def test_a_mission_without_landings_has_nothing_to_assess():
    head = MISSION.split("phases:")[0]
    truth = build_trajectory_from_config(read_mission_text(
        head + "phases:\n  - {type: speed_ramp, duration_s: 5, speed_end_kt: 170}\n"),
        tau_i=0.5).truth
    assert truth.landings == ()
    assert landing_assessment(truth, _trials(truth, [0, 0, 0])) == []


def test_no_error_gives_no_angles(truth):
    for landing in landing_assessment(truth, _trials(truth, [0, 0, 0])):
        assert landing.azimuth == pytest.approx(0.0, abs=1e-9)
        assert landing.elevation == pytest.approx(0.0, abs=1e-9)
        assert landing.success.all() and landing.probability == 1.0


@pytest.mark.parametrize("heading_deg", [0.0, 80.0, 215.0])
def test_the_aircraft_is_off_by_the_opposite_of_the_error(heading_deg):
    gate = _gate(heading_deg)
    psi = np.radians(heading_deg)
    ahead = np.array([np.cos(psi), np.sin(psi), 0.0])
    right = np.array([-np.sin(psi), np.cos(psi), 0.0])
    down = np.array([0.0, 0.0, 1.0])
    H = gate.height

    # The estimate to the right: the aircraft is to the left
    azimuth, elevation = approach_angles(gate, 30.0 * right)
    assert azimuth == pytest.approx(-np.arctan(30.0 / 1000.0))
    assert elevation == pytest.approx(np.arctan(H / np.hypot(1000.0, 30.0)) - np.arctan(H / 1000.0))
    # The estimate too low: the aircraft is too high
    azimuth, elevation = approach_angles(gate, 10.0 * down)
    assert azimuth == pytest.approx(0.0, abs=1e-12)
    assert elevation == pytest.approx(np.arctan((H + 10.0) / 1000.0) - np.arctan(H / 1000.0))
    # The estimate ahead: the aircraft is farther out, so below the glide path
    azimuth, elevation = approach_angles(gate, 100.0 * ahead)
    assert azimuth == pytest.approx(0.0, abs=1e-12)
    assert elevation == pytest.approx(np.arctan(H / 1100.0) - np.arctan(H / 1000.0))


def test_an_aircraft_past_the_aim_point_is_not_a_success():
    # Estimated 3 km behind where it is: on the centreline, but beyond the runway
    azimuth, _ = approach_angles(_gate(), [-3000.0, 0.0, 0.0])
    assert abs(azimuth) == pytest.approx(np.pi)


def test_trials_succeed_within_both_limits(truth):
    gate = truth.landings[0]
    psi = gate.heading
    right = np.array([-np.sin(psi), np.cos(psi), 0.0])
    down = np.array([0.0, 0.0, 1.0])
    at_az = gate.distance * np.tan(gate.azimuth_limit)
    glide = np.arctan(gate.height / gate.distance)
    above, below = (abs(gate.distance * np.tan(glide + s * gate.elevation_limit) - gate.height)
                    for s in (1, -1))
    errors = [0.99 * at_az * right, -0.99 * at_az * right, 0.99 * above * down,
              -0.99 * below * down,                                          # inside
              1.01 * at_az * right, -1.01 * at_az * right, 1.01 * above * down,
              -1.01 * below * down]                                          # outside
    first = landing_assessment(truth, _trials(truth, errors))[0]
    assert first.gate is gate
    assert first.success.tolist() == [True] * 4 + [False] * 4
    assert first.probability == 0.5
    assert first.interval == wilson_interval(4, 8)


def test_the_error_is_the_one_at_the_gate(truth):
    # An estimate drifting downward from the start: each landing sees its own time's error
    mc = _trials(truth, [0, 0, 0])
    mc = mc._replace(est_h_b=mc.est_h_b - 0.02 * truth.t)
    for gate, landing in zip(truth.landings, landing_assessment(truth, mc)):
        expected = (np.arctan((gate.height + 0.02 * gate.t) / gate.distance)
                    - np.arctan(gate.height / gate.distance))
        assert landing.elevation == pytest.approx(expected, rel=1e-6)


def test_a_run_cancelled_before_its_first_trial_says_nothing(truth):
    for landing in landing_assessment(truth, _trials(truth, np.zeros((0, 3)))):
        assert np.isnan(landing.probability) and landing.interval == (0.0, 1.0)


def test_trials_of_another_run_are_refused(truth):
    mc = _trials(truth, [0, 0, 0])
    with pytest.raises(ValueError, match="not from the same run"):
        landing_assessment(truth, mc._replace(est_L_b=mc.est_L_b[:, :-1]))


@pytest.mark.parametrize("successes, n, expected", [
    (8, 10, (0.4902, 0.9433)), (0, 10, (0.0, 0.2775)), (10, 10, (0.7225, 1.0)),
    (50, 100, (0.4038, 0.5962))])
def test_wilson_interval_matches_published_values(successes, n, expected):
    assert wilson_interval(successes, n) == pytest.approx(expected, abs=1e-4)


@pytest.mark.parametrize("successes, n", [(10, 8), (1, 0), (-1, 5), (0, -1)])
def test_wilson_interval_refuses_impossible_counts(successes, n):
    with pytest.raises(ValueError, match="between 0 and n"):
        wilson_interval(successes, n)


def _covariance(truth, P):
    """A prediction with position covariances P [m²] at the start, middle and end of the truth."""
    P = np.broadcast_to(P, (3, 3, 3))
    var = np.zeros((3, 9))
    var[:, 6:9] = np.diagonal(P, axis1=1, axis2=2)
    return CovarianceResult(np.linspace(0.0, truth.t[-1], 3), var, P[:, 0, 1], P[:, 0, 2], P[:, 1, 2])


def _on_the_approach(gate, along, across, down, correlation=0.0):
    """The NED covariance of errors along and across the approach, and down [m].

    They are independent, but for the correlation of those along and down.
    """
    c, s = np.cos(gate.heading), np.sin(gate.heading)
    axes = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    P = np.diag([along ** 2, across ** 2, down ** 2])
    P[0, 2] = P[2, 0] = correlation * along * down
    return axes @ P @ axes.T


def _sampled_probability(gate, P):
    """The share of a million random errors of covariance P within the gate's limits."""
    sampled = np.random.default_rng(0).multivariate_normal(np.zeros(3), P, size=1_000_000)
    azimuth, elevation = approach_angles(gate, sampled)
    return np.mean((np.abs(azimuth) <= gate.azimuth_limit)
                   & (np.abs(elevation) <= gate.elevation_limit))


@pytest.mark.parametrize("across, down", [(20.0, 5.0), (60.0, 15.0), (300.0, 40.0),
                                          (0.0, 15.0), (60.0, 0.0), (0.0, 0.0)])
def test_the_prediction_matches_the_closed_form_of_independent_axes(truth, across, down):
    for i, gate in enumerate(truth.landings):
        P = _on_the_approach(gate, 0.0, across, down)
        predicted = landing_prediction(truth, _covariance(truth, P))[i]
        assert predicted.gate is gate
        # Without an along-track error the limits are distances at the gate
        glide = np.arctan(gate.height / gate.distance)
        side = gate.distance * np.tan(gate.azimuth_limit)
        low, high = (gate.distance * np.tan(glide + s * gate.elevation_limit) - gate.height
                     for s in (-1, 1))
        expected = ((2.0 * ndtr(side / across) - 1.0 if across else 1.0)
                    * (ndtr(high / down) - ndtr(low / down) if down else 1.0))
        assert predicted.probability == pytest.approx(expected, abs=2e-3)


@pytest.mark.parametrize("along, across, down", [(300.0, 300.0, 0.1), (500.0, 40.0, 10.0),
                                                 (2000.0, 60.0, 5.0)])
def test_the_prediction_counts_the_along_track_error(truth, along, across, down):
    gate = truth.landings[0]
    P = _on_the_approach(gate, along, across, down)
    probability = landing_prediction(truth, _covariance(truth, P))[0].probability
    assert probability == pytest.approx(_sampled_probability(gate, P), abs=2e-3)
    # Leaving the along-track error out would promise far more
    without = _on_the_approach(gate, 0.0, across, down)
    assert landing_prediction(truth, _covariance(truth, without))[0].probability > 1.3 * probability


def test_the_prediction_counts_the_correlation_with_the_vertical_error(truth):
    # An aircraft farther out needs to be higher to stay on the glide path
    gate = truth.landings[0]
    probability = {}
    for correlation in (-0.9, 0.0, 0.9):
        P = _on_the_approach(gate, 300.0, 40.0, 15.0, correlation)
        probability[correlation] = landing_prediction(truth, _covariance(truth, P))[0].probability
        assert probability[correlation] == pytest.approx(_sampled_probability(gate, P), abs=2e-3)
    assert probability[-0.9] + 0.05 < probability[0.0] < probability[0.9] - 0.05


def test_the_prediction_is_the_one_at_the_gate(truth):
    # A covariance growing steadily from none: each landing sees its own time's
    full = _on_the_approach(truth.landings[0], 100.0, 60.0, 15.0)
    grown = landing_prediction(truth, _covariance(truth, full * np.array([0.0, 0.5, 1.0])[:, None, None]))
    for i, gate in enumerate(truth.landings):
        there = _covariance(truth, full * gate.t / truth.t[-1])
        assert grown[i].probability == pytest.approx(
            landing_prediction(truth, there)[i].probability, abs=1e-4)


def test_a_prediction_of_another_flight_is_refused(truth):
    cov = _covariance(truth, np.eye(3))
    shorter = CovarianceResult(0.5 * cov.t, cov.var, cov.cov_NE, cov.cov_ND, cov.cov_ED)
    with pytest.raises(ValueError, match="not of the same flight"):
        landing_prediction(truth, shorter)


def test_the_predicted_angle_covariance_is_that_of_small_errors():
    gate = _gate(heading_deg=35.0)
    A = np.array([[3.0, 0.0, 0.0], [1.0, 2.0, 0.0], [-0.5, 0.4, 1.0]])      # correlated, metres
    angles = approach_angles(gate, np.random.default_rng(0).normal(size=(200_000, 3)) @ A.T)
    J = _angle_jacobian(gate)
    expected = np.cov(angles)
    scale = np.sqrt(np.outer(np.diag(expected), np.diag(expected)))
    assert J @ (A @ A.T) @ J.T / scale == pytest.approx(expected / scale, abs=0.01)
