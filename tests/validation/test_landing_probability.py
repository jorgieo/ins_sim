"""Validation: a landing's probability of success, predicted and from Monte Carlo.

The covariance prediction of `landing_prediction` against 500 trials of
`landing_assessment`, on a sortie with a touch and go and a full stop, 3
and 11 minutes into the flight, for three grades of IMU.
"""

from pathlib import Path

import numpy as np
import pytest
from scipy.special import bdtr, bdtrc

from ins_sim.config import default_imu_spec_path
from ins_sim.config.checks import read_mission_text
from ins_sim.evaluation.covariance import covariance_analysis
from ins_sim.evaluation.landing import landing_assessment, landing_prediction
from ins_sim.evaluation.monte_carlo import run_monte_carlo
from ins_sim.sensors.imu import load_imu_spec
from ins_sim.trajectory.kinematics import build_trajectory_from_config

EXAMPLES = Path(__file__).resolve().parents[2] / "docs" / "examples" / "imu"
SPECS = {"packaged": default_imu_spec_path(), "tactical": EXAMPLES / "tactical_grade.yaml",
         "MEMS": EXAMPLES / "mems_grade.yaml"}
N_TRIALS = 500


def _truth(azimuth_limit_deg=2.5, elevation_limit_deg=0.7):
    """The sortie's truth. The limits change its gates only, not its samples."""
    landing = f"""runway: {{airport: TJBQ, runway: "08"}}
    approach: {{speed_kt: 140, final_length_nm: 3}}
    touchdown: {{speed_kt: 125}}
    assess: {{azimuth_limit_deg: {azimuth_limit_deg}, elevation_limit_deg: {elevation_limit_deg}}}"""
    return build_trajectory_from_config(read_mission_text(f"""format: 2
simulation_time: {{dt_s: 1.0}}
start:
  airborne: {{lat_deg: 18.49, lon_deg: -67.27, alt_ft: 1800, heading_deg: 80, speed_kt: 160}}
phases:
  - type: landing
    label: Touch and go
    {landing}
    after_touchdown: touch_and_go
  - {{type: takeoff, pitch_deg: 8, speed_kt: 160, duration_s: 20}}
  - {{type: climb, pitch_deg: 8, speed_kt: 160, to_altitude_ft: 1800}}
  - type: landing
    label: Full stop
    {landing}
""")).truth


@pytest.fixture(scope="module")
def runs():
    """Each IMU's trials and prediction on the sortie, run when first asked for."""
    truth, done = _truth(), {}

    def run(grade):
        if grade not in done:
            spec = load_imu_spec(str(SPECS[grade]))
            done[grade] = (run_monte_carlo(truth, spec, N_TRIALS, seed=0),
                           covariance_analysis(truth, spec))
        return truth, *done[grade]
    return run


@pytest.mark.parametrize("grade", ["packaged", "tactical"])
def test_the_prediction_is_within_the_trials_interval(runs, grade):
    truth, mc, cov = runs(grade)
    trials, predicted = landing_assessment(truth, mc), landing_prediction(truth, cov)
    assert [landing.gate.label for landing in trials] == ["Touch and go", "Full stop"]
    for landing, prediction in zip(trials, predicted, strict=True):
        assert prediction.gate is landing.gate
        assert len(landing.success) == N_TRIALS
        low, high = landing.interval
        assert low <= prediction.probability <= high


def test_the_predicted_ellipse_holds_95_percent_of_the_trials(runs):
    truth, mc, cov = runs("packaged")
    for landing, prediction in zip(landing_assessment(truth, mc), landing_prediction(truth, cov),
                                   strict=True):
        angles = np.stack([landing.azimuth, landing.elevation])
        distance2 = np.sum(angles * np.linalg.solve(prediction.cov_angles, angles), axis=0)
        assert np.mean(distance2 <= -2.0 * np.log(0.05)) == pytest.approx(0.95, abs=0.04)


def test_rare_successes_are_as_rare_as_predicted(runs):
    """With the MEMS IMU about 2 trials in 500 are expected to succeed at the
    first landing, and none at the second. A 95% interval would often miss so
    small a probability by chance, so the number that succeed need only be
    one that the predicted probability gives more than once in 1000 runs."""
    truth, mc, cov = runs("MEMS")
    for landing, prediction in zip(landing_assessment(truth, mc), landing_prediction(truth, cov),
                                   strict=True):
        n, p = int(landing.success.sum()), prediction.probability
        assert p < 0.01
        assert bdtr(n, N_TRIALS, p) > 0.001                              # n or fewer
        assert n == 0 or bdtrc(n - 1, N_TRIALS, p) > 0.001               # n or more


def test_a_later_landing_is_less_likely_to_succeed(runs):
    truth, mc, cov = runs("packaged")
    first, second = landing_assessment(truth, mc)
    assert second.interval[1] < first.interval[0]
    first, second = landing_prediction(truth, cov)
    assert second.probability < first.probability


def test_a_tactical_and_a_mems_imu_differ(runs):
    (tactical, _), (mems, _) = (landing_assessment(*runs(grade)[:2])
                                for grade in ("tactical", "MEMS"))
    assert mems.interval[1] < tactical.interval[0]
    (tactical, _), (mems, _) = (landing_prediction(runs(grade)[0], runs(grade)[2])
                                for grade in ("tactical", "MEMS"))
    assert mems.probability < 0.2 * tactical.probability


@pytest.mark.parametrize("limits_deg, probability", [((60.0, 60.0), 1.0), ((1e-4, 1e-4), 0.0)])
def test_limits_that_all_or_none_of_the_trials_meet(runs, limits_deg, probability):
    _, mc, cov = runs("packaged")
    truth = _truth(*limits_deg)
    for landing, prediction in zip(landing_assessment(truth, mc), landing_prediction(truth, cov),
                                   strict=True):
        assert landing.success.all() if probability else not landing.success.any()
        assert landing.probability == prediction.probability == probability
        # The interval still leaves room for a rare outcome
        low, high = landing.interval
        assert (low, high)[int(probability)] == probability and 0.005 < high - low < 0.01
