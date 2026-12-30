"""Landing assessment: how likely an INS-guided approach is to end in a landing.

`landing_assessment` takes the navigation errors of a Monte Carlo run at
each landing's decision-height gate and turns them into the angles a pilot
would be off the approach, seen from the aim point. A trial succeeds when
both angles are within the landing's limits, and the share that succeed
estimates the probability of a successful landing. `landing_prediction`
gives the same probability from a covariance analysis, without the trials.

The aircraft is assumed to be guided by its INS estimate: the estimate
follows the planned approach, so the aircraft itself is off the approach by
the opposite of the navigation error.
"""

from functools import cache
from typing import TYPE_CHECKING, NamedTuple

import numpy as np
import numpy.typing as npt
from scipy.special import ndtri

from ins_sim.core.wander import wander_position
from ins_sim.evaluation.errors import _in_wander, _turned_back, position_error

if TYPE_CHECKING:
    from ins_sim.evaluation.covariance import CovarianceResult
    from ins_sim.evaluation.monte_carlo import MonteCarloResult
    from ins_sim.trajectory.kinematics import LandingGate, TruthTrajectory

__all__ = ["LandingSuccess", "LandingPrediction", "landing_assessment", "landing_prediction",
           "approach_angles", "wilson_interval"]

_Z95 = 1.959963984540054        # 97.5th percentile of the standard normal


class LandingSuccess(NamedTuple):
    """How the trials of a Monte Carlo run fare at one landing's gate.

    Attributes:
        gate: The landing's gate and limits.
        azimuth: Azimuth error of each trial, positive right of the
            approach as flown, shape (n_trials,) [rad].
        elevation: Elevation error of each trial, positive above the glide
            path, shape (n_trials,) [rad].
        success: Whether each trial is within both limits, shape (n_trials,).
        probability: Share of the trials that succeed; NaN without trials.
        interval: The 95% Wilson interval (low, high) of the probability.
    """

    gate: "LandingGate"
    azimuth: np.ndarray
    elevation: np.ndarray
    success: np.ndarray
    probability: float
    interval: tuple[float, float]


class LandingPrediction(NamedTuple):
    """How likely a landing is to succeed, from a covariance analysis.

    Attributes:
        gate: The landing's gate and limits.
        probability: Predicted probability that both angles are within the
            limits.
        cov_angles: Covariance of the azimuth and elevation errors, to
            first order in the position error, shape (2, 2) [rad²]. It
            describes their spread only while the position error is small
            beside the distance to the aim point; the probability has no
            such limit.
    """

    gate: "LandingGate"
    probability: float
    cov_angles: np.ndarray


def landing_assessment(truth: "TruthTrajectory", mc: "MonteCarloResult"
                       ) -> list[LandingSuccess]:
    """Estimates each landing's probability of success from a Monte Carlo run.

    Each trial's position error is taken where the truth passes the gate,
    interpolated between the samples on either side of it.

    Args:
        truth: The truth the trials were run on, built from a mission.
        mc: The trials, from `ins_sim.evaluation.monte_carlo.run_monte_carlo`.

    Returns:
        list[LandingSuccess]: One per landing, in the order flown; empty
            when the mission has none.

    Raises:
        ValueError: If the trials don't have the truth's number of samples.

    Examples:
        A five-minute flight to a field, on the default IMU:

        >>> from ins_sim.config.checks import read_mission_text
        >>> from ins_sim.evaluation.landing import landing_assessment
        >>> from ins_sim.evaluation.monte_carlo import run_monte_carlo
        >>> from ins_sim.sensors.imu import IMUSpec
        >>> from ins_sim.trajectory.kinematics import build_trajectory_from_config
        >>> mission = read_mission_text('''
        ... format: 2
        ... simulation_time: {dt_s: 0.5}
        ... start:
        ...   airborne: {lat_deg: 18.5, lon_deg: -67.4, alt_ft: 2000, heading_deg: 80, speed_kt: 160}
        ... phases:
        ...   - type: landing
        ...     site: {lat_deg: 18.5, lon_deg: -67.1, elevation_ft: 200, heading_deg: 80}
        ...     approach: {speed_kt: 140}
        ...     touchdown: {speed_kt: 120}
        ... ''')
        >>> truth = build_trajectory_from_config(mission).truth
        >>> mc = run_monte_carlo(truth, IMUSpec(), n_trials=5)
        >>> landing, = landing_assessment(truth, mc)
        >>> landing.azimuth.shape
        (5,)
        >>> 0.0 <= landing.interval[0] <= landing.probability <= landing.interval[1] <= 1.0
        True
    """
    if mc.est_L_b.shape[1] != len(truth.t):
        raise ValueError(f"the trials have {mc.est_L_b.shape[1]} samples and the truth "
                         f"{len(truth.t)}: they are not from the same run")
    return [_assess(gate, _error_at(gate.t, truth, mc)) for gate in truth.landings]


def landing_prediction(truth: "TruthTrajectory", cov: "CovarianceResult"
                       ) -> list[LandingPrediction]:
    """Predicts each landing's probability of success from a covariance analysis.

    The probability `landing_assessment` converges to as the number of
    trials grows, as long as the navigation errors follow the linear model.
    The position error at the gate is Gaussian with zero mean, and its
    covariance is interpolated between the predictions on either side. The
    probability is the share of a fixed set of 131,072 evenly spread points
    of that distribution whose angles are within the limits, so the result
    is repeatable, and good to about 0.001.

    Args:
        truth: The truth the prediction was made on, built from a mission.
        cov: The prediction, from
            `ins_sim.evaluation.covariance.covariance_analysis`.

    Returns:
        list[LandingPrediction]: One per landing, in the order flown; empty
            when the mission has none.

    Raises:
        ValueError: If the prediction doesn't end when the truth does.

    Examples:
        The flight of `landing_assessment`, without running any trials:

        >>> from ins_sim.config.checks import read_mission_text
        >>> from ins_sim.evaluation.covariance import covariance_analysis
        >>> from ins_sim.evaluation.landing import landing_prediction
        >>> from ins_sim.sensors.imu import IMUSpec
        >>> from ins_sim.trajectory.kinematics import build_trajectory_from_config
        >>> mission = read_mission_text('''
        ... format: 2
        ... simulation_time: {dt_s: 0.5}
        ... start:
        ...   airborne: {lat_deg: 18.5, lon_deg: -67.4, alt_ft: 2000, heading_deg: 80, speed_kt: 160}
        ... phases:
        ...   - type: landing
        ...     site: {lat_deg: 18.5, lon_deg: -67.1, elevation_ft: 200, heading_deg: 80}
        ...     approach: {speed_kt: 140}
        ...     touchdown: {speed_kt: 120}
        ... ''')
        >>> truth = build_trajectory_from_config(mission).truth
        >>> landing, = landing_prediction(truth, covariance_analysis(truth, IMUSpec()))
        >>> landing.probability > 0.95
        True
    """
    if not np.isclose(cov.t[-1], truth.t[-1]):
        raise ValueError(f"the prediction ends at {cov.t[-1]:g} s and the truth at "
                         f"{truth.t[-1]:g} s: they are not of the same flight")
    P = cov.cov_delta_r_eb_n
    predictions = []
    for gate in truth.landings:
        P_gate = np.array([[np.interp(gate.t, cov.t, P[:, i, j]) for j in range(3)]
                           for i in range(3)])
        J = _angle_jacobian(gate)
        predictions.append(LandingPrediction(gate, _probability(gate, P_gate), J @ P_gate @ J.T))
    return predictions


def approach_angles(gate: "LandingGate", delta_r_eb_n: npt.ArrayLike
                    ) -> tuple[np.ndarray, np.ndarray]:
    """Angles an INS-guided aircraft is off the approach at the gate, from the aim point.

    The aircraft is at the gate less its position error. Its azimuth error
    is the angle between the approach course and its direction from the aim
    point, and its elevation error the elevation of that direction less the
    glide path's.

    Args:
        gate: The landing's gate.
        delta_r_eb_n: Position error at the gate, estimate minus truth,
            resolved in NED, shape (..., 3) [m].

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (azimuth, elevation) errors,
            each of shape (...) [rad]: positive right of the approach as
            flown, and above the glide path.

    Examples:
        An estimate 20 m too far left puts the aircraft 20 m to the right:

        >>> import numpy as np
        >>> from ins_sim.evaluation.landing import approach_angles
        >>> from ins_sim.trajectory.kinematics import LandingGate
        >>> gate = LandingGate(phase=0, label=None, t=0.0, heading=0.0, distance=1000.0,
        ...                    height=50.0, azimuth_limit=0.04, elevation_limit=0.01)
        >>> azimuth, elevation = approach_angles(gate, [0.0, -20.0, 0.0])
        >>> round(float(np.degrees(azimuth)), 2)
        1.15
    """
    delta_N, delta_E, delta_D = np.moveaxis(np.asarray(delta_r_eb_n, dtype=float), -1, 0)
    # --8<-- [start:approach_angles]
    cos_hdg, sin_hdg = np.cos(gate.heading), np.sin(gate.heading)
    # Where the aircraft is, from the aim point: back along the approach,
    # to its right, and up. The planned position is (distance, 0, height).
    back = gate.distance + (delta_N * cos_hdg + delta_E * sin_hdg)
    right = delta_N * sin_hdg - delta_E * cos_hdg
    up = gate.height + delta_D
    azimuth = np.arctan2(right, back)
    elevation = (np.arctan2(up, np.hypot(back, right))
                 - np.arctan2(gate.height, gate.distance))
    # --8<-- [end:approach_angles]
    return azimuth, elevation


def wilson_interval(successes: int, n: int) -> tuple[float, float]:
    """The 95% Wilson score interval of a probability, from n independent trials.

    Unlike the normal approximation it stays within 0 to 1, and has a
    sensible width when all or none of the trials succeed.

    Args:
        successes: Number of trials that succeed.
        n: Number of trials.

    Returns:
        tuple[float, float]: (low, high). Without trials, (0, 1).

    Raises:
        ValueError: If `successes` is not between 0 and `n`.

    Examples:
        >>> from ins_sim.evaluation.landing import wilson_interval
        >>> low, high = wilson_interval(10, 10)
        >>> round(low, 3), round(high, 3)
        (0.722, 1.0)
    """
    if not 0 <= successes <= n:
        raise ValueError(f"successes must be between 0 and n = {n}, not {successes}")
    if n == 0:
        return 0.0, 1.0
    # --8<-- [start:wilson]
    p, z2 = successes / n, _Z95 ** 2
    centre = (p + z2 / (2 * n)) / (1 + z2 / n)
    half = _Z95 / (1 + z2 / n) * np.sqrt(p * (1 - p) / n + z2 / (4 * n * n))
    # --8<-- [end:wilson]
    # At the ends the bound is exactly 0 or 1, but for rounding
    return (0.0 if successes == 0 else float(centre - half),
            1.0 if successes == n else float(centre + half))


def _error_at(t, truth, mc):
    """Each trial's position error at time t, shape (n_trials, 3) [m]."""
    k = min(max(int(t / truth.tau_i), 0), len(truth.t) - 2)
    at = slice(k, k + 2)
    delta_r = position_error(mc.est_L_b[:, at], mc.est_lambda_b[:, at], mc.est_h_b[:, at],
                             truth.L_b[at], truth.lambda_b[at], truth.h_b[at])
    part = t / truth.tau_i - k
    if _in_wander(truth):
        # North may turn between the samples: interpolate in wander axes, and
        # then back to North at the gate, which its heading is measured from
        delta_r = _turned_back(delta_r, truth.psi_nw[at])
        C_e_w = (1.0 - part) * truth.C_e_w[k] + part * truth.C_e_w[k + 1]
        return _turned_back((1.0 - part) * delta_r[:, 0] + part * delta_r[:, 1],
                            -wander_position(C_e_w).psi_nw)
    return (1.0 - part) * delta_r[:, 0] + part * delta_r[:, 1]


@cache
def _normal_points(n=2 ** 17):
    """n evenly spread points of the standard normal distribution in 3-D, shape (n, 3).

    An additive recurrence on the powers of the root of g^4 = g + 1, which
    fills the unit cube evenly, mapped through the normal's inverse CDF.
    """
    g = 1.2207440846057596
    points = ndtri((0.5 + np.arange(1, n + 1)[:, None] * g ** -np.arange(1.0, 4.0)) % 1.0)
    points.setflags(write=False)            # shared by every call
    return points


def _probability(gate, P):
    """The probability of success with a position-error covariance P at the gate, (3, 3) [m²]."""
    # --8<-- [start:landing_probability]
    # A square root by eigenvalues, as P may be singular
    variances, axes = np.linalg.eigh(P)
    root = axes * np.sqrt(np.maximum(variances, 0.0))
    return float(np.mean(_within_limits(gate, *approach_angles(gate, _normal_points() @ root.T))))
    # --8<-- [end:landing_probability]


def _angle_jacobian(gate):
    """Derivatives of (azimuth, elevation) by the NED position error at zero error, (2, 3) [rad/m]."""
    cos_hdg, sin_hdg = np.cos(gate.heading), np.sin(gate.heading)
    slant2 = gate.distance ** 2 + gate.height ** 2
    return np.array([
        [sin_hdg / gate.distance, -cos_hdg / gate.distance, 0.0],
        [-gate.height * cos_hdg / slant2, -gate.height * sin_hdg / slant2,
         gate.distance / slant2]])


def _within_limits(gate, azimuth, elevation):
    """Whether each pair of angles is within the gate's limits."""
    return ((np.abs(azimuth) <= gate.azimuth_limit)
            & (np.abs(elevation) <= gate.elevation_limit))


def _assess(gate, delta_r):
    """The `LandingSuccess` of trials with position errors delta_r at the gate."""
    azimuth, elevation = approach_angles(gate, delta_r)
    success = _within_limits(gate, azimuth, elevation)
    n, passed = len(success), int(np.count_nonzero(success))
    return LandingSuccess(gate, azimuth, elevation, success,
                          passed / n if n else float("nan"), wilson_interval(passed, n))
