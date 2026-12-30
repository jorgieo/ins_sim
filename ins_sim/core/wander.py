"""
Wander-azimuth frame: a level frame that works everywhere, the poles included.

North has no direction at a pole, and close to one the NED axes spin about
the vertical ever faster. The wander-azimuth frame w has the same Down axis as
NED, but it is carried along without turning about Down relative to the
Earth. Its x axis points at the wander angle psi_nw from North, clockwise
seen from above:

    C_n^w = [[ cos psi_nw, sin psi_nw, 0],
             [-sin psi_nw, cos psi_nw, 0],
             [          0,          0, 1]]

The horizontal position is the matrix C_e^w, which turns ECEF axes into wander
axes. Its rows are the w axes in ECEF: the last one is Down, which gives the
latitude and longitude. Its last column is the Earth's axis in w, which gives
the Earth rate. Nothing here divides by cos L_b.

Symbols follow Groves (2013); see [Notation & conventions][notation-conventions].
"""

import math
from typing import NamedTuple

import numpy as np
import numpy.typing as npt

from ins_sim.core.earth_model import (WGS84_A, WGS84_E2, WGS84_OMEGA, _G_E,
                                      _K_SOMIGLIANA, horizontal_offset_n)

# Below this cos L_b, a few nanometres from a pole, the longitude is only
# rounding errors, so it is set to a given value.
_AT_POLE = 1e-15


class WanderPosition(NamedTuple):
    """The position and the wander angle that a matrix C_e^w holds.

    Attributes:
        L_b: Geodetic latitude [rad].
        lambda_b: Longitude, from -pi to pi [rad].
        psi_nw: Wander angle, from North to the frame's x axis, clockwise
            seen from above, from -pi to pi [rad].
    """

    L_b: float | np.ndarray
    lambda_b: float | np.ndarray
    psi_nw: float | np.ndarray


def wander_matrix(L_b: npt.ArrayLike, lambda_b: npt.ArrayLike,
                  psi_nw: npt.ArrayLike) -> np.ndarray:
    """Computes C_e^w from a position and a wander angle.

    Args:
        L_b: Geodetic latitude, scalar or shape (M,) [rad].
        lambda_b: Longitude, scalar or shape (M,) [rad].
        psi_nw: Wander angle, scalar or shape (M,) [rad].

    Returns:
        numpy.ndarray: C_e^w, which turns a vector's ECEF components into
            its wander components, shape (3, 3) or (M, 3, 3).

    Examples:
        At 0° N 0° E with no wander, the axes are North, East and Down:

        >>> from ins_sim.core.wander import wander_matrix
        >>> C_e_w = wander_matrix(0.0, 0.0, 0.0)
        >>> (C_e_w @ [0.0, 0.0, 1.0]).tolist()       # the Earth's axis is North
        [1.0, 0.0, 0.0]
    """
    L_b, lambda_b, psi_nw = np.broadcast_arrays(L_b, lambda_b, psi_nw)
    sL, cL = np.sin(L_b), np.cos(L_b)
    sl, cl = np.sin(lambda_b), np.cos(lambda_b)
    sp, cp = np.sin(psi_nw), np.cos(psi_nw)
    return np.stack([
        np.stack([-cp * sL * cl - sp * sl, -cp * sL * sl + sp * cl, cp * cL], axis=-1),
        np.stack([sp * sL * cl - cp * sl, sp * sL * sl + cp * cl, -sp * cL], axis=-1),
        np.stack([-cL * cl, -cL * sl, -sL], axis=-1),
    ], axis=-2)


def wander_position(C_e_w: npt.ArrayLike, lambda_pole: float = 0.0) -> WanderPosition:
    """Finds the latitude, longitude and wander angle that C_e^w holds.

    The latitude keeps its precision up to the poles. The longitude and the
    wander angle each lose theirs towards a pole, but together they always
    give `C_e_w` back, so a direction in w stays right.

    At a pole, within a few nanometres, only the two together mean anything:
    psi_nw - lambda_b at the North Pole, and psi_nw + lambda_b at the South
    Pole. The longitude is then given as `lambda_pole`, and the wander angle
    is the one that goes with it.

    Args:
        C_e_w: C_e^w, shape (3, 3) or (M, 3, 3).
        lambda_pole: Longitude to give at a pole [rad]. Defaults to 0.

    Returns:
        WanderPosition: (L_b, lambda_b, psi_nw) [rad], each a scalar or of
            shape (M,).

    Examples:
        >>> from ins_sim.core.wander import wander_matrix, wander_position
        >>> position = wander_position(wander_matrix(1.2, -0.5, 0.3))
        >>> [round(float(x), 12) for x in position]
        [1.2, -0.5, 0.3]
    """
    C = np.asarray(C_e_w, dtype=float)
    cos_L = np.hypot(C[..., 2, 0], C[..., 2, 1])
    # Not asin: near a pole it turns a rounding error of 1e-16 into 0.1 m
    L_b = np.arctan2(-C[..., 2, 2], cos_L)
    lambda_b = np.where(cos_L < _AT_POLE, lambda_pole,
                        np.arctan2(-C[..., 2, 1], -C[..., 2, 0]))
    # From East at that longitude, not from the last column, whose first two
    # terms are only rounding errors near a pole: this keeps the two consistent
    sl, cl = np.sin(lambda_b), np.cos(lambda_b)
    psi_nw = np.arctan2(cl * C[..., 0, 1] - sl * C[..., 0, 0],
                        cl * C[..., 1, 1] - sl * C[..., 1, 0])
    return WanderPosition(L_b, lambda_b[()], psi_nw)


def meridian_convergence(L_b1: npt.ArrayLike, lambda_b1: npt.ArrayLike, L_b2: npt.ArrayLike,
                         lambda_b2: npt.ArrayLike) -> np.ndarray:
    """How much a direction's heading grows when it is carried from one position to another.

    The meridians aren't parallel, so a level direction carried straight
    there, without turning about Down, has another heading at the end. Close
    to a pole the difference is nearly that of the longitudes.

    Args:
        L_b1: Latitude carried from, broadcast against the others [rad].
        lambda_b1: Longitude carried from [rad].
        L_b2: Latitude carried to [rad].
        lambda_b2: Longitude carried to [rad].

    Returns:
        numpy.ndarray: The heading at the second position less that at the
            first [rad].

    Examples:
        At 60° N, a kilometre East turns North by almost a minute of arc:

        >>> import numpy as np
        >>> from ins_sim.core.wander import meridian_convergence
        >>> L_b, d_lambda = np.deg2rad(60.0), 1000.0 / (6.39e6 * 0.5)
        >>> turn = meridian_convergence(L_b, 0.0, L_b, d_lambda)
        >>> round(float(np.rad2deg(turn)) * 60.0, 2)
        0.93
    """
    # --8<-- [start:meridian_convergence]
    half = 0.5 * (np.asarray(lambda_b2) - lambda_b1)
    mean = 0.5 * (np.asarray(L_b2) + L_b1)
    return 2.0 * np.arctan2(np.sin(half) * np.sin(mean),
                            np.cos(half) * np.cos(0.5 * (np.asarray(L_b2) - L_b1)))
    # --8<-- [end:meridian_convergence]


def _ned_states(C_e_w: np.ndarray, v_eb_w: np.ndarray, lambda_b0: float) -> tuple:
    """A flight's wander states as (L_b, lambda_b, psi_nw, v_eb_n), one row per sample.

    The longitude is continuous, from `lambda_b0` at the first sample, and
    is also `lambda_b0` at a pole. The North and East axes there are those
    of that meridian.
    """
    L_b, lambda_b, psi_nw = wander_position(C_e_w, lambda_b0)
    lambda_b = np.unwrap(lambda_b)
    lambda_b += 2.0 * np.pi * np.round((lambda_b0 - lambda_b[0]) / (2.0 * np.pi))
    cos_psi, sin_psi = np.cos(psi_nw), np.sin(psi_nw)
    v_eb_n = np.stack([cos_psi * v_eb_w[:, 0] - sin_psi * v_eb_w[:, 1],
                       sin_psi * v_eb_w[:, 0] + cos_psi * v_eb_w[:, 1], v_eb_w[:, 2]], axis=-1)
    return L_b, lambda_b, psi_nw, v_eb_n


def _surface_position(L_b: np.ndarray, lambda_b: np.ndarray, h_b: np.ndarray) -> np.ndarray:
    """A flight's `r_lb_l` in wander axes, where it may cross a pole.

    Distances over the surface from the start, along North and East there, so
    it has no jump at a pole or at the date line.
    """
    north, east = horizontal_offset_n(L_b, lambda_b, L_b[0], lambda_b[0], h_b[0])
    return np.stack([north, east, h_b[0] - h_b], axis=-1)


def earth_rate_w(C_e_w: npt.ArrayLike) -> np.ndarray:
    """Computes the Earth's rotation rate resolved in the wander-azimuth frame.

    Args:
        C_e_w: C_e^w, shape (3, 3) or (M, 3, 3).

    Returns:
        numpy.ndarray: omega_ie^w [rad/s], shape (3,) or (M, 3).
    """
    return WGS84_OMEGA * np.asarray(C_e_w)[..., :, 2]


def transport_rate_w(v_eb_w: npt.ArrayLike, C_e_w: npt.ArrayLike,
                     h_b: npt.ArrayLike) -> np.ndarray:
    """Computes the wander-azimuth frame's rotation rate relative to the Earth.

    It has no part about Down, which is what defines the frame, so it stays
    bounded at the poles, where `transport_rate_n` doesn't.

    Args:
        v_eb_w: Velocity of the body relative to the Earth, resolved in w,
            shape (3,) or (M, 3) [m/s].
        C_e_w: C_e^w, shape (3, 3) or (M, 3, 3).
        h_b: Geodetic height, scalar or shape (M,) [m].

    Returns:
        numpy.ndarray: omega_ew^w [rad/s], shape (3,) or (M, 3).

    Examples:
        At 250 m/s over the North Pole:

        >>> import numpy as np
        >>> from ins_sim.core.wander import transport_rate_w, wander_matrix
        >>> pole = wander_matrix(np.pi / 2, 0.0, 0.0)
        >>> omega_ew_w = transport_rate_w([250.0, 0.0, 0.0], pole, 4572.0)
        >>> [round(float(x), 3) + 0.0 for x in np.rad2deg(omega_ew_w) * 3600]   # °/h
        [0.0, -8.052, 0.0]
    """
    v, C = np.asarray(v_eb_w), np.asarray(C_e_w)
    omega_x, omega_y, omega_z = _transport_rate(
        v[..., 0], v[..., 1], C[..., 0, 2], C[..., 1, 2], C[..., 2, 2],
        np.asarray(h_b), np.sqrt)
    return np.stack(np.broadcast_arrays(omega_x, omega_y, omega_z), axis=-1)


def _transport_rate(v_x, v_y, D_13, D_23, D_33, h_b, sqrt):
    """omega_ew^w from the last column of C_e^w, for floats or arrays alike.

    The meridian radius R_N applies along North and the transverse radius
    R_E along East. Their difference vanishes as cos² L_b at the poles, and
    written as `k` it leaves nothing to divide by.
    """
    den2 = 1.0 - WGS84_E2 * D_33 * D_33
    R_E = WGS84_A / sqrt(den2)
    R_N = R_E * (1.0 - WGS84_E2) / den2
    a = 1.0 / (R_E + h_b)
    k = R_E * WGS84_E2 / (den2 * (R_N + h_b)) * a
    p = D_13 * v_x + D_23 * v_y                       # cos L_b times v_N
    return a * v_y + k * p * D_23, -a * v_x - k * p * D_13, 0.0


def advance_wander_matrix(C_e_w: npt.ArrayLike, theta_ew_w: npt.ArrayLike) -> np.ndarray:
    """Carries C_e^w through a rotation of the wander-azimuth frame.

    Exact for a rotation about a fixed axis, whatever its size. The result is
    pulled back to orthonormal, so rounding errors don't build up over a
    long flight.

    Args:
        C_e_w: C_e^w before the step, shape (3, 3) or (M, 3, 3).
        theta_ew_w: The rotation of w relative to the Earth over the step,
            resolved in w: `transport_rate_w` times the time step, shape
            (3,) or (M, 3) [rad].

    Returns:
        numpy.ndarray: C_e^w after the step, shape (3, 3) or (M, 3, 3).
    """
    C, theta = np.asarray(C_e_w, dtype=float), np.asarray(theta_ew_w, dtype=float)
    angle = np.sqrt(np.sum(theta * theta, axis=-1))[..., None, None]
    zero = np.zeros_like(theta[..., 0])
    x, y, z = theta[..., 0], theta[..., 1], theta[..., 2]
    skew = np.stack([np.stack([zero, -z, y], axis=-1),
                     np.stack([z, zero, -x], axis=-1),
                     np.stack([-y, x, zero], axis=-1)], axis=-2)
    # exp(-[theta x]); np.sinc(u) is sin(pi u) / (pi u), safe at 0
    turn = (np.eye(3) - np.sinc(angle / np.pi) * skew
            + 0.5 * np.sinc(angle / (2.0 * np.pi)) ** 2 * (skew @ skew))
    C = turn @ C
    return 1.5 * C - 0.5 * C @ np.swapaxes(C, -1, -2) @ C


# Scalar versions for the strapdown loop, as in `earth_model`: plain floats,
# with C_e^w as the nine floats of its rows, one after another.

def _earth_rate_w_scalar(C: tuple) -> tuple[float, float, float]:
    """`earth_rate_w` for one sample [rad/s]."""
    return WGS84_OMEGA * C[2], WGS84_OMEGA * C[5], WGS84_OMEGA * C[8]


def _transport_rate_w_scalar(v_x: float, v_y: float, C: tuple,
                             h_b: float) -> tuple[float, float, float]:
    """`transport_rate_w` for one sample [rad/s]."""
    return _transport_rate(v_x, v_y, C[2], C[5], C[8], h_b, math.sqrt)


def _gravity_w_scalar(D_33: float, h_b: float) -> float:
    """`normal_gravity` for one sample [m/s²], from C_e^w's last term, -sin L_b."""
    sin2_L = D_33 * D_33
    g0 = _G_E * (1.0 + _K_SOMIGLIANA * sin2_L) / math.sqrt(1.0 - WGS84_E2 * sin2_L)
    return g0 * (1.0 - 2.0 * h_b / WGS84_A)


def _advance_wander_scalar(C: tuple, theta_x: float, theta_y: float) -> tuple:
    """`advance_wander_matrix` for one sample, turning about x and y only."""
    angle = math.sqrt(theta_x * theta_x + theta_y * theta_y)
    if angle > 0.0:
        s = math.sin(angle) / angle
        half = math.sin(0.5 * angle) / (0.5 * angle)
        c = 0.5 * half * half
    else:
        s, c = 1.0, 0.5
    # exp(-[theta x]) with theta_z = 0
    t_xy = c * theta_x * theta_y
    t_xx, t_yy = 1.0 - c * theta_y * theta_y, 1.0 - c * theta_x * theta_x
    t_x, t_y = s * theta_x, s * theta_y
    t_zz = 1.0 - c * angle * angle
    a1, a2, a3, b1, b2, b3, d1, d2, d3 = C
    x1, x2, x3 = (t_xx * a1 + t_xy * b1 - t_y * d1, t_xx * a2 + t_xy * b2 - t_y * d2,
                  t_xx * a3 + t_xy * b3 - t_y * d3)
    y1, y2, y3 = (t_xy * a1 + t_yy * b1 + t_x * d1, t_xy * a2 + t_yy * b2 + t_x * d2,
                  t_xy * a3 + t_yy * b3 + t_x * d3)
    z1, z2, z3 = (t_y * a1 - t_x * b1 + t_zz * d1, t_y * a2 - t_x * b2 + t_zz * d2,
                  t_y * a3 - t_x * b3 + t_zz * d3)
    # 1.5 C - 0.5 (C C^T) C
    xx = 1.5 - 0.5 * (x1 * x1 + x2 * x2 + x3 * x3)
    yy = 1.5 - 0.5 * (y1 * y1 + y2 * y2 + y3 * y3)
    zz = 1.5 - 0.5 * (z1 * z1 + z2 * z2 + z3 * z3)
    xy = -0.5 * (x1 * y1 + x2 * y2 + x3 * y3)
    xz = -0.5 * (x1 * z1 + x2 * z2 + x3 * z3)
    yz = -0.5 * (y1 * z1 + y2 * z2 + y3 * z3)
    return (xx * x1 + xy * y1 + xz * z1, xx * x2 + xy * y2 + xz * z2, xx * x3 + xy * y3 + xz * z3,
            xy * x1 + yy * y1 + yz * z1, xy * x2 + yy * y2 + yz * z2, xy * x3 + yy * y3 + yz * z3,
            xz * x1 + yz * y1 + zz * z1, xz * x2 + yz * y2 + zz * z2, xz * x3 + yz * y3 + zz * z3)
