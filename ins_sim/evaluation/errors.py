"""Navigation error definitions, in Groves (2013) notation.

Every error is the **estimate minus the truth**. `attitude_error`,
`velocity_error` and `position_error` define the three in the local NED axes,
which is also what the linearized error model (covariance analysis)
propagates. `position_errors`, `velocity_errors` and `attitude_errors` take a
whole run, and resolve its errors in the axes its truth was flown in, so
they also hold close to a pole. The definitions are spelled out on
[Notation & conventions][notation-conventions].
"""

from typing import TYPE_CHECKING

import numpy as np
import numpy.typing as npt
from scipy.spatial.transform import Rotation

from ins_sim.core.earth_model import horizontal_offset_n
from ins_sim.core.wander import meridian_convergence

if TYPE_CHECKING:
    from ins_sim.evaluation.monte_carlo import MonteCarloResult
    from ins_sim.trajectory.kinematics import TruthTrajectory


def _refuse_wander(truth, analysis: str) -> None:
    """Raises ValueError for a truth in wander axes, which the covariance analysis can't use yet.

    It works in North, East and Down. Over a pole that gives wrong results,
    often without an error.

    Args:
        truth: The truth trajectory given to the analysis.
        analysis: Its name, to start the message with.
    """
    if _in_wander(truth):
        raise ValueError(f"{analysis} doesn't support a truth in wander axes yet; "
                         "away from the poles, build it with nav_frame=\"ned\"")


def _in_wander(truth) -> bool:
    return getattr(truth, "nav_frame", "ned") == "wander"


def attitude_error(est_C_b_n: Rotation, C_b_n: Rotation) -> np.ndarray:
    """Computes the attitude error delta_psi_nb^n.

    The small rotation that takes the true attitude to the estimated one:
    C_b^n(estimated) = exp([delta_psi_nb^n ^]) · C_b^n(true), so
    delta_psi_nb^n is the rotation vector of C_b^n(estimated)·C_n^b(true).
    Its components are the North tilt, the East tilt and the Down
    (heading) error, resolved in NED.

    Args:
        est_C_b_n: Estimated body-to-NED attitude (scipy Rotation, single
            or stacked).
        C_b_n: True body-to-NED attitude, with the same stacking.

    Returns:
        numpy.ndarray: delta_psi_nb^n, shape (3,) or (M, 3) [rad].

    Examples:
        A 1 mrad heading error appears on the Down component:

        >>> from scipy.spatial.transform import Rotation
        >>> from ins_sim.evaluation.errors import attitude_error
        >>> C_b_n = Rotation.from_euler("ZYX", [30.0, 2.0, 5.0], degrees=True)
        >>> est_C_b_n = Rotation.from_rotvec([0.0, 0.0, 1e-3]) * C_b_n
        >>> [round(float(x), 6) for x in attitude_error(est_C_b_n, C_b_n)]
        [0.0, 0.0, 0.001]
    """
    # --8<-- [start:attitude_error]
    return (est_C_b_n * C_b_n.inv()).as_rotvec()
    # --8<-- [end:attitude_error]


def position_error(est_L_b: npt.ArrayLike, est_lambda_b: npt.ArrayLike,
                   est_h_b: npt.ArrayLike, L_b: npt.ArrayLike,
                   lambda_b: npt.ArrayLike, h_b: npt.ArrayLike) -> np.ndarray:
    """Computes the position error delta_r_eb^n, resolved in NED at the true position.

    The horizontal error is the distance over the Earth's surface from the
    true to the estimated position, along North and East at the true one
    (`horizontal_offset_n`). The vertical one is the height error. While the
    error is small beside the distance to a pole, this is

        delta_r_eb^n = [(R_N + h_b)·delta_L_b,
                        (R_E + h_b)·cos(L_b)·delta_lambda_b,
                        −delta_h_b]

    with the radii of curvature at the true latitude. Unlike that formula,
    it also holds close to a pole.

    Args:
        est_L_b: Estimated latitude [rad], shape (..., M).
        est_lambda_b: Estimated longitude [rad], shape (..., M).
        est_h_b: Estimated height [m], shape (..., M).
        L_b: True latitude [rad], shape (M,), broadcast against the
            estimates.
        lambda_b: True longitude [rad], shape (M,).
        h_b: True height [m], shape (M,).

    Returns:
        numpy.ndarray: delta_r_eb^n, shape (..., M, 3) [m].

    Examples:
        A 1 µrad latitude error at 45° N is about 6.4 m North; a height
        estimate 10 m too high is a −10 m Down error:

        >>> import numpy as np
        >>> from ins_sim.evaluation.errors import position_error
        >>> L_b = np.deg2rad(45.0)
        >>> delta_r = position_error(L_b + 1e-6, 0.0, 10.0, L_b, 0.0, 0.0)
        >>> [round(float(x), 2) + 0.0 for x in delta_r]
        [6.37, 0.0, -10.0]
    """
    # --8<-- [start:position_error]
    north, east = horizontal_offset_n(est_L_b, est_lambda_b, L_b, lambda_b, h_b)
    return np.stack(np.broadcast_arrays(north, east, np.asarray(h_b) - est_h_b), axis=-1)
    # --8<-- [end:position_error]


def velocity_error(est_v_eb_n: npt.ArrayLike, v_eb_n: npt.ArrayLike) -> np.ndarray:
    """Computes the velocity error delta_v_eb^n.

    Args:
        est_v_eb_n: Estimated velocity resolved in NED, shape (..., M, 3)
            [m/s].
        v_eb_n: True velocity resolved in NED, shape (M, 3) [m/s].

    Returns:
        numpy.ndarray: delta_v_eb^n, shape (..., M, 3) [m/s].
    """
    return np.asarray(est_v_eb_n) - np.asarray(v_eb_n)


def position_errors(truth: "TruthTrajectory", mc: "MonteCarloResult") -> np.ndarray:
    """Position errors of a Monte Carlo run, in the axes its truth was flown in.

    `position_error`, resolved in NED or, for a truth in wander axes, in
    those: its first two components are then along the frame's x and y axes,
    which stay smooth across a pole. The horizontal and vertical errors, and
    so the CEP and the percentiles, are the same in either.

    Args:
        truth: The truth the trials were run on.
        mc: The trials, a `MonteCarloResult` or anything with its position
            estimates, each of shape (..., M).

    Returns:
        numpy.ndarray: The errors, shape (..., M, 3) [m].
    """
    delta_r = position_error(mc.est_L_b, mc.est_lambda_b, mc.est_h_b,
                             truth.L_b, truth.lambda_b, truth.h_b)
    return _turned_back(delta_r, truth.psi_nw) if _in_wander(truth) else delta_r


def velocity_errors(truth: "TruthTrajectory", mc: "MonteCarloResult") -> np.ndarray:
    """Velocity errors of a Monte Carlo run, in the axes its truth was flown in.

    In NED this is `velocity_error`: the estimate's components along North
    and East where it believes it is, less the truth's where it is. Close to
    a pole those directions differ, so for a truth in wander axes the
    estimate is first carried to the true position, without turning about
    Down, and both are resolved in the truth's axes.

    Args:
        truth: The truth the trials were run on.
        mc: The trials, a `MonteCarloResult` or anything with its position
            and velocity estimates.

    Returns:
        numpy.ndarray: The errors, shape (..., M, 3) [m/s].
    """
    if not _in_wander(truth):
        return velocity_error(mc.est_v_eb_n, truth.v_eb_n)
    turn = _from_the_estimates_north(truth, mc.est_L_b, mc.est_lambda_b)
    return _turned_back(np.asarray(mc.est_v_eb_n), turn) - truth.v_eb_w


def attitude_errors(truth: "TruthTrajectory", est_C_b_n: Rotation, est_L_b: np.ndarray,
                    est_lambda_b: np.ndarray) -> np.ndarray:
    """Attitude errors of one trial, in the axes its truth was flown in.

    In NED this is `attitude_error`: tilts and a heading measured from level
    and North where the estimate believes it is. The heading error then
    includes how much North turns between the two positions, about
    delta_lambda_b·sin(L_b). For a truth in wander axes that part, which
    grows without limit close to a pole, is left out, as in
    `velocity_errors`.

    Args:
        truth: The truth the trial was run on.
        est_C_b_n: Estimated body-to-NED attitude, M rotations.
        est_L_b: Estimated latitude, shape (M,) [rad].
        est_lambda_b: Estimated longitude, shape (M,) [rad].

    Returns:
        numpy.ndarray: The errors, shape (M, 3) [rad].
    """
    if not _in_wander(truth):
        return attitude_error(est_C_b_n, truth.C_b_n)
    turn = _from_the_estimates_north(truth, est_L_b, est_lambda_b)
    return attitude_error(Rotation.from_euler("z", -turn[:, None]) * est_C_b_n, truth.C_b_w)


def error_axes(truth: "TruthTrajectory") -> tuple[str, str, str]:
    """Names of the axes a run's errors are resolved in, to label them with.

    Args:
        truth: The truth the trials were run on.

    Returns:
        tuple[str, str, str]: ("North", "East", "Down"), or ("x", "y", "Down")
            for a truth in wander axes. Those start out as North and East.
    """
    return ("x", "y", "Down") if _in_wander(truth) else ("North", "East", "Down")


def _from_the_estimates_north(truth, est_L_b, est_lambda_b):
    """The angle from the estimate's North to the truth's wander x axis [rad]."""
    return truth.psi_nw + meridian_convergence(truth.L_b, truth.lambda_b, est_L_b, est_lambda_b)


def _turned_back(vectors, angle):
    """Resolves level-frame vectors, (..., 3), in axes turned about Down by an angle [rad]."""
    c, s = np.cos(angle), np.sin(angle)
    first, second = vectors[..., 0], vectors[..., 1]
    return np.stack([c * first + s * second, c * second - s * first, vectors[..., 2]], axis=-1)
