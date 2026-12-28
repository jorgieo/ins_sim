"""Strapdown inertial navigation in a local-level frame.

`strapdown_navgrade` integrates gyro and accelerometer outputs into
attitude, velocity and curvilinear position on the rotating WGS-84 Earth,
accounting for Earth rate, transport rate, Coriolis and normal gravity.
An optional barometric height measurement stabilizes the vertical channel,
which is unstable when the navigator runs on inertial sensors alone. See the
[Strapdown mechanization][strapdown-mechanization] theory page.

It works in North, East and Down, or, to cross or start at a pole, in the
wander-azimuth frame of `ins_sim.core.wander`.
"""

import math
from collections.abc import Sequence
from typing import Literal, NamedTuple

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from ins_sim.core.earth_model import (
    _earth_rate_scalar as earth_rate_n,
    _gravity_scalar as normal_gravity,
    _radii_scalar as wgs84_radii,
    _transport_rate_scalar as transport_rate_n,
)
from ins_sim.core.wander import (_advance_wander_scalar, _gravity_w_scalar,
                                 _transport_rate, _transport_rate_w_scalar,
                                 _earth_rate_w_scalar, wander_matrix, wander_position)


#: Shown by the GUI and the CLI when the precision mechanization runs on
#: truth IMU outputs that are not oversampled.
PRECISION_WITHOUT_OVERSAMPLING = (
    "the precision mechanization expects an integrating IMU; with truth "
    "oversampling off, the truth's outputs are exact for the basic update, "
    "and the precision corrections add an error of their own")


class NavState(NamedTuple):
    """Navigation state at one epoch: the initial condition of the mechanization.

    Attributes:
        L_b: Geodetic latitude [rad].
        lambda_b: Longitude [rad].
        h_b: Geodetic height [m].
        v_eb_n: Velocity of the body relative to the Earth, resolved in
            NED, shape (3,) [m/s].
        q_b_n: Body-to-NED attitude quaternion, scalar-last [x, y, z, w]
            (scipy convention), shape (4,).
    """

    L_b: float
    lambda_b: float
    h_b: float
    v_eb_n: np.ndarray
    q_b_n: np.ndarray


class NavSolution(NamedTuple):
    """Navigation solution history from the strapdown mechanization.

    Attributes:
        r_lb_l: Position relative to the start point, resolved in the
            start point's NED axes, shape (M, 3) [m].
        L_b: Geodetic latitude, shape (M,) [rad].
        lambda_b: Longitude, shape (M,) [rad].
        h_b: Geodetic height, shape (M,) [m].
        v_eb_n: Velocity resolved in NED, shape (M, 3) [m/s].
        q_b_n: Body-to-NED attitude quaternion, scalar-last, shape (M, 4).
    """

    r_lb_l: np.ndarray
    L_b: np.ndarray
    lambda_b: np.ndarray
    h_b: np.ndarray
    v_eb_n: np.ndarray
    q_b_n: np.ndarray


class WanderNavSolution(NavSolution):
    """The solution of `strapdown_navgrade` in wander axes.

    It is a `NavSolution`, unpacks as one, and also has the states the
    navigator integrated. Those stay smooth across a pole, where the
    longitude and the North and East components jump, and where `r_lb_l`,
    which is worked out from the longitude, means nothing.

    Create one with the six values of a `NavSolution` and the four below as
    keywords.

    Attributes:
        C_e_w: The horizontal position: the matrix that turns ECEF into
            wander components, shape (M, 3, 3).
        v_eb_w: Velocity resolved in wander axes, shape (M, 3) [m/s].
        q_b_w: Body-to-wander attitude quaternion, scalar-last, shape (M, 4).
        psi_nw: Wander angle, from North to the frame's x axis, clockwise
            seen from above, shape (M,) [rad]. It starts at 0, except at
            a pole, where it also holds the start's longitude (see
            `ins_sim.core.wander.wander_position`).
    """

    C_e_w: np.ndarray
    v_eb_w: np.ndarray
    q_b_w: np.ndarray
    psi_nw: np.ndarray

    def __new__(cls, *args, C_e_w, v_eb_w, q_b_w, psi_nw, **kwargs):
        self = super().__new__(cls, *args, **kwargs)
        self.C_e_w, self.v_eb_w, self.q_b_w, self.psi_nw = C_e_w, v_eb_w, q_b_w, psi_nw
        return self

    def _replace(self, **changes):
        return type(self)(**{**self._asdict(), **vars(self), **changes})

    def __getnewargs_ex__(self):               # for copy and pickle
        return tuple(self), vars(self)


Vec3 = tuple[float, float, float]


def _cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    """Cross product of two 3-vectors, as a tuple of floats.

    The strapdown loop works on plain floats: numpy's call overhead on
    3-element arrays costs far more than the arithmetic.
    """
    a0, a1, a2 = a
    b0, b1, b2 = b
    return (a1 * b2 - a2 * b1, a2 * b0 - a0 * b2, a0 * b1 - a1 * b0)


def _coning(alpha_prev: Sequence[float], alpha: Sequence[float]) -> Vec3:
    """`coning_correction` on tuples of floats."""
    # --8<-- [start:coning]
    coning = _cross(alpha_prev, alpha)
    return tuple(alpha[i] + coning[i] / 12.0 for i in range(3))
    # --8<-- [end:coning]


def _sculling(alpha_prev: Sequence[float], upsilon_prev: Sequence[float],
              alpha: Sequence[float], upsilon: Sequence[float]) -> Vec3:
    """`sculling_correction` on tuples of floats."""
    # --8<-- [start:sculling]
    rotation = _cross(alpha, upsilon)
    sculling = [a + b for a, b in zip(_cross(alpha_prev, upsilon),
                                      _cross(upsilon_prev, alpha))]
    return tuple(upsilon[i] + 0.5 * rotation[i] + sculling[i] / 12.0
                 for i in range(3))
    # --8<-- [end:sculling]


# Attitude arithmetic on plain floats. The loop carries C_b^n as a
# scalar-last unit quaternion (x, y, z, w), scipy's convention, and as the
# 3×3 matrix it gives, flattened row by row; a scipy Rotation object per step
# costs several times the arithmetic.

Quat = tuple[float, float, float, float]
Mat3 = tuple[float, float, float, float, float, float, float, float, float]


def _quat_from_rotvec(phi: Sequence[float]) -> Quat:
    """Unit quaternion of the rotation vector phi [rad] (scipy's `from_rotvec`)."""
    x, y, z = phi
    angle = math.sqrt(x * x + y * y + z * z)
    if angle <= 1e-3:              # Taylor series of sin(angle/2)/angle
        angle2 = angle * angle
        scale = 0.5 - angle2 / 48.0 + angle2 * angle2 / 3840.0
    else:
        scale = math.sin(0.5 * angle) / angle
    return (scale * x, scale * y, scale * z, math.cos(0.5 * angle))


def _quat_mul(p: Sequence[float], q: Sequence[float]) -> Quat:
    """Quaternion product p·q, the rotation q followed by p (scipy's `p * q`)."""
    px, py, pz, pw = p
    qx, qy, qz, qw = q
    return (pw * qx + qw * px + (py * qz - pz * qy),
            pw * qy + qw * py + (pz * qx - px * qz),
            pw * qz + qw * pz + (px * qy - py * qx),
            pw * qw - (px * qx + py * qy + pz * qz))


def _quat_normalize(q: Sequence[float]) -> Quat:
    """q scaled to unit length, which removes the rounding drift of the products."""
    x, y, z, w = q
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    return (x / norm, y / norm, z / norm, w / norm)


def _dcm(q: Sequence[float]) -> Mat3:
    """Direction cosine matrix of a unit quaternion, row by row (scipy's `as_matrix`)."""
    x, y, z, w = q
    x2, y2, z2, w2 = x * x, y * y, z * z, w * w
    xy, zw, xz, yw, yz, xw = x * y, z * w, x * z, y * w, y * z, x * w
    return (x2 - y2 - z2 + w2, 2.0 * (xy - zw), 2.0 * (xz + yw),
            2.0 * (xy + zw), -x2 + y2 - z2 + w2, 2.0 * (yz - xw),
            2.0 * (xz - yw), 2.0 * (yz + xw), -x2 - y2 + z2 + w2)


def _rotate(C: Mat3, v: Sequence[float]) -> Vec3:
    """C·v: v resolved through the rotation C (scipy's `apply`)."""
    c00, c01, c02, c10, c11, c12, c20, c21, c22 = C
    v0, v1, v2 = v
    return (c00 * v0 + c01 * v1 + c02 * v2,
            c10 * v0 + c11 * v1 + c12 * v2,
            c20 * v0 + c21 * v1 + c22 * v2)


def _rotate_back(C: Mat3, v: Sequence[float]) -> Vec3:
    """Cᵀ·v: v resolved through the inverse rotation (scipy's `inv().apply`)."""
    c00, c01, c02, c10, c11, c12, c20, c21, c22 = C
    v0, v1, v2 = v
    return (c00 * v0 + c10 * v1 + c20 * v2,
            c01 * v0 + c11 * v1 + c21 * v2,
            c02 * v0 + c12 * v1 + c22 * v2)


def coning_correction(alpha_prev: np.ndarray, alpha: np.ndarray) -> np.ndarray:
    """Body rotation vector over one IMU interval, with the coning correction.

    Adds to the integrated gyro output the coning term of Savage's
    one-sample-plus-previous algorithm, which estimates from the previous
    interval's increment how much the rotation axis turned within this one.

    Args:
        alpha_prev: Attitude increment alpha_ib^b of the previous
            interval, shape (3,) [rad]; zeros at the first interval.
        alpha: Attitude increment alpha_ib^b of this interval, the
            integral of omega_ib^b over it, shape (3,) [rad].

    Returns:
        numpy.ndarray: Rotation vector of the body relative to inertial
            space over the interval, shape (3,) [rad].

    Examples:
        A rotation about a fixed axis has no coning:

        >>> import numpy as np
        >>> from ins_sim.navigation.strapdown import coning_correction
        >>> coning_correction(np.array([0.0, 0.0, 0.1]), np.array([0.0, 0.0, 0.1])).tolist()
        [0.0, 0.0, 0.1]
    """
    return np.array(_coning(alpha_prev, alpha))


def sculling_correction(alpha_prev: np.ndarray, upsilon_prev: np.ndarray,
                        alpha: np.ndarray, upsilon: np.ndarray) -> np.ndarray:
    """Velocity increment over one IMU interval, with rotation and sculling corrections.

    Resolves the integrated accelerometer output in the body axes at the
    start of the interval. The rotation term accounts for the body turning
    while the specific force is integrated; the sculling term (Savage's
    one-sample-plus-previous algorithm) for rotation and specific force
    oscillating together within the interval.

    Args:
        alpha_prev: Attitude increment of the previous interval, shape (3,)
            [rad]; zeros at the first interval.
        upsilon_prev: Specific-force increment of the previous interval,
            shape (3,) [m/s]; zeros at the first interval.
        alpha: Attitude increment alpha_ib^b of this interval, shape (3,)
            [rad].
        upsilon: Specific-force increment upsilon_ib^b of this interval,
            the integral of f_ib^b over it, shape (3,) [m/s].

    Returns:
        numpy.ndarray: Specific-force velocity increment resolved in the
            body axes at the start of the interval, shape (3,) [m/s].

    Examples:
        Rolling through 0.1 rad while sensing 1 m/s along the body y axis
        turns part of that increment towards z:

        >>> import numpy as np
        >>> from ins_sim.navigation.strapdown import sculling_correction
        >>> zero = np.zeros(3)
        >>> sculling_correction(zero, zero, np.array([0.1, 0.0, 0.0]),
        ...                     np.array([0.0, 1.0, 0.0])).tolist()
        [0.0, 1.0, 0.05]
    """
    return np.array(_sculling(alpha_prev, upsilon_prev, alpha, upsilon))


def strapdown_navgrade(meas_omega_ib_b: np.ndarray, meas_f_ib_b: np.ndarray,
                       init_state: NavState | Sequence, tau_i: float,
                       meas_h_b: np.ndarray | None = None,
                       baro_tau: float = 100.0,
                       mechanization: Literal["basic", "precision"] = "basic",
                       nav_frame: Literal["ned", "wander"] = "ned",
                       ) -> NavSolution:
    """Runs local-level strapdown integration with rotating-Earth corrections.

    Each step (Groves notation):

    1. Evaluate omega_ie^n, omega_en^n and g(L_b, h_b) at the current state.
    2. Body rate relative to the navigation frame:
       `omega_nb^b = omega_ib^b − C_n^b·(omega_ie^n + omega_en^n)`.
    3. Update C_b^n with the exact rotation-vector exponential of
       omega_nb^b·tau_i.
    4. Resolve specific force into NED: `f_ib^n = C_b^n·f_ib^b`.
    5. Velocity update, forward Euler:
       `dv_eb^n/dt = f_ib^n − (2·omega_ie^n + omega_en^n) × v_eb^n + g_b^n`.
    6. Curvilinear position update, forward Euler.

    With `mechanization="precision"` the IMU outputs are read as the
    increments of an integrating IMU, alpha_ib^b = omega·tau_i and
    upsilon_ib^b = f·tau_i, and steps 2 to 6 become:

    - Attitude: `C_b^n(+) = exp(−[omega_in^n·tau_i ×])·C_b^n(−)·exp([phi ×])`,
      with phi from `coning_correction`.
    - Velocity: the increment from `sculling_correction`, resolved in NED
      with the start attitude and corrected for half the nav frame's
      rotation over the interval, replaces f_ib^n·tau_i.
    - Position: the trapezoidal rule on the velocities at both ends.

    With `nav_frame="wander"` the same steps run in the wander-azimuth frame
    w in place of n, for either mechanization. The latitude and longitude
    are held as the matrix C_e^w, which step 6 turns through
    omega_ew^w·tau_i. Nothing divides by cos L_b, so the navigator can
    start at a pole or cross one. Away from the poles the two frames give
    the same solution, apart from the integration error of each.

    Args:
        meas_omega_ib_b: Gyro output, angular rate of the body relative to
            inertial space resolved in body axes, shape (M, 3) [rad/s].
        meas_f_ib_b: Accelerometer output, specific force resolved in body
            axes, shape (M, 3) [m/s²].
        init_state: Initial state (L_b, lambda_b, h_b, v_eb_n, q_b_n): a
            NavState, or any sequence of those five values in that order.
        tau_i: Integration interval [s].
        meas_h_b: Optional barometric height measurement, shape (M,) [m].
            When provided it drives a third-order baro-damped vertical
            channel: the INS-minus-baro height residual feeds proportional
            corrections into the height and vertical-velocity updates plus
            an integral state that absorbs steady vertical accelerometer
            error. This stabilises the inherently unstable vertical channel
            of a free-inertial navigator (the +√(2g/R) eigenvalue from the
            free-air gravity gradient). When None the vertical channel runs
            free-inertial and diverges accordingly. Defaults to None.
        baro_tau: Time constant of the baro-damping loop [s]; the three
            gains place a triple pole at −1/baro_tau. Only used when
            meas_h_b is given. Defaults to 100.0.
        mechanization: "basic" (the steps above, first order in tau_i) or
            "precision" (coning, rotation and sculling corrections and a
            trapezoidal position update). Defaults to "basic".
        nav_frame: The axes to integrate in: "ned", or "wander" for
            flights near or over a pole. Defaults to "ned".

    Returns:
        NavSolution: (r_lb_l, L_b, lambda_b, h_b, v_eb_n, q_b_n) at every
            sample; unpacks positionally in that order. With
            `nav_frame="wander"`, a `WanderNavSolution`, which also has the
            wander-frame states.

    Examples:
        A level IMU at rest senses only Earth rate and gravity, and the
        navigator stays exactly at rest:

        >>> import numpy as np
        >>> from scipy.spatial.transform import Rotation
        >>> from ins_sim.core.earth_model import earth_rate_n, normal_gravity
        >>> from ins_sim.navigation.strapdown import NavState, strapdown_navgrade
        >>> L_b = np.deg2rad(45.0)
        >>> gyro = np.tile(earth_rate_n(L_b), (100, 1))
        >>> accel = np.tile([0.0, 0.0, -normal_gravity(L_b, 0.0)], (100, 1))
        >>> start = NavState(L_b, 0.0, 0.0, np.zeros(3), Rotation.identity().as_quat())
        >>> nav = strapdown_navgrade(gyro, accel, start, tau_i=0.1)
        >>> float(np.abs(nav.v_eb_n).max())
        0.0
    """
    if mechanization not in ("basic", "precision"):
        raise ValueError(f"Unknown mechanization: {mechanization!r}")
    if nav_frame not in ("ned", "wander"):
        raise ValueError(f"Unknown nav_frame: {nav_frame!r}")
    precision = mechanization == "precision"
    if nav_frame == "wander":
        return _strapdown_wander(meas_omega_ib_b, meas_f_ib_b, init_state, tau_i,
                                 meas_h_b, baro_tau, precision)
    M = len(meas_omega_ib_b)
    # The loop works on plain floats and lists, which index and add far
    # faster than numpy's 3-element arrays; the arrays are built at the end.
    gyro = np.asarray(meas_omega_ib_b, dtype=float).tolist()
    accel = np.asarray(meas_f_ib_b, dtype=float).tolist()
    if meas_h_b is not None:
        baro = np.asarray(meas_h_b, dtype=float).tolist()

    L_b0, lambda_b0, h_b0, v_eb_n0, q_b_n0 = init_state
    L, lam, h = float(L_b0), float(lambda_b0), float(h_b0)  # state at step k
    v_N, v_E, v_D = (float(x) for x in v_eb_n0)
    q_b_n = tuple(Rot.from_quat(q_b_n0).as_quat().reshape(4).tolist())  # normalized
    L_hist, lambda_hist, h_hist = [L], [lam], [h]
    v_hist = [(v_N, v_E, v_D)]
    q_hist = [tuple(np.asarray(q_b_n0, dtype=float).reshape(4).tolist())]
    alpha_prev = upsilon_prev = (0.0, 0.0, 0.0)  # previous interval's increments,
                                                 # for the precision mechanization

    # --8<-- [start:baro_gains]
    # Third-order baro-damping gains: triple pole at -1/baro_tau for the
    # (height error, vertical-velocity error, accel-error integrator) loop.
    if meas_h_b is not None:
        K1 = 3.0 / baro_tau
        K2 = 3.0 / baro_tau ** 2
        K3 = 1.0 / baro_tau ** 3
        acc_corr = 0.0                 # integral state [m/s²], → -δa_D
    # --8<-- [end:baro_gains]

    for k in range(M - 1):
        v_eb_n = (v_N, v_E, v_D)
        C_b_n = _dcm(q_b_n)
        # --8<-- [start:frame_rates]
        # --- 1. Local rotating-Earth quantities at step k --------------
        omega_ie_n = earth_rate_n(L)
        omega_en_n = transport_rate_n(v_N, v_E, L, h)
        omega_in_n = [omega_ie_n[i] + omega_en_n[i] for i in range(3)]  # nav-frame rate
        g = normal_gravity(L, h)                       # g_b^n = [0, 0, g]
        # --8<-- [end:frame_rates]

        if precision:
            # --8<-- [start:precision_midpoint]
            # The nav-frame rate, gravity and Coriolis at the middle of the
            # interval, extrapolated from this step and the previous one.
            coriolis = _cross([2.0 * omega_ie_n[i] + omega_en_n[i] for i in range(3)],
                              v_eb_n)
            gravity_coriolis = (-coriolis[0], -coriolis[1], g - coriolis[2])
            if k == 0:
                omega_in_prev, gravity_coriolis_prev = omega_in_n, gravity_coriolis
            omega_in_mid = [1.5 * omega_in_n[i] - 0.5 * omega_in_prev[i]
                            for i in range(3)]
            gravity_coriolis_mid = [1.5 * gravity_coriolis[i] - 0.5 * gravity_coriolis_prev[i]
                                    for i in range(3)]
            omega_in_prev, gravity_coriolis_prev = omega_in_n, gravity_coriolis
            # --8<-- [end:precision_midpoint]

            # --8<-- [start:precision_attitude]
            alpha = [x * tau_i for x in gyro[k]]               # alpha_ib^b
            upsilon = [x * tau_i for x in accel[k]]            # upsilon_ib^b
            zeta = [x * tau_i for x in omega_in_mid]           # nav-frame rotation
            phi = _coning(alpha_prev, alpha)
            q_b_n_next = _quat_mul(_quat_mul(_quat_from_rotvec([-x for x in zeta]), q_b_n),
                                   _quat_from_rotvec(phi))
            # --8<-- [end:precision_attitude]

            # --8<-- [start:precision_velocity]
            dv_b = _sculling(alpha_prev, upsilon_prev, alpha, upsilon)
            dv_n = _rotate(C_b_n, dv_b)
            turn = _cross(zeta, _rotate(C_b_n, upsilon))
            v_next = [v_eb_n[i] + (dv_n[i] - 0.5 * turn[i]) + gravity_coriolis_mid[i] * tau_i
                      for i in range(3)]
            # --8<-- [end:precision_velocity]
            if meas_h_b is not None:
                baro_residual = h - baro[k]
                v_next[2] += (K2 * baro_residual + acc_corr) * tau_i
                acc_corr += K3 * baro_residual * tau_i

            # --8<-- [start:precision_position]
            R_N, R_E = wgs84_radii(L)
            h_next = h - 0.5 * (v_D + v_next[2]) * tau_i
            L_pred = L + v_N / (R_N + h) * tau_i
            R_N_next, R_E_next = wgs84_radii(L_pred)
            L_next = L + 0.5 * (v_N / (R_N + h)
                                + v_next[0] / (R_N_next + h_next)) * tau_i
            lam_next = lam + 0.5 * (
                v_E / ((R_E + h) * math.cos(L))
                + v_next[1] / ((R_E_next + h_next) * math.cos(L_next))) * tau_i
            # --8<-- [end:precision_position]
            if meas_h_b is not None:
                h_next -= K1 * baro_residual * tau_i
            alpha_prev, upsilon_prev = alpha, upsilon

        else:
            # --8<-- [start:body_rate]
            # --- 2. Body rate relative to the nav frame ------------------
            # The gyro saw omega_ib^b. Subtract the nav frame's own rotation
            # (resolved in body axes) to get what drives the b→n attitude update.
            omega_in_b = _rotate_back(C_b_n, omega_in_n)       # C_n^b = (C_b^n)ᵀ
            omega_nb_b = [gyro[k][i] - omega_in_b[i] for i in range(3)]
            # --8<-- [end:body_rate]

            # --8<-- [start:attitude_update]
            # --- 3. Attitude update (exact rotation-vector exponential) ---
            dq = _quat_from_rotvec([x * tau_i for x in omega_nb_b])
            q_b_n_next = _quat_mul(q_b_n, dq)                  # right-mult: body increment
            # --8<-- [end:attitude_update]

            # --8<-- [start:specific_force_transform]
            # --- 4. Specific force in NED (forward Euler — consistent with
            #        the truth IMU, which uses the same first-order scheme) ---
            f_ib_n = _rotate(C_b_n, accel[k])
            # --8<-- [end:specific_force_transform]

            # --8<-- [start:velocity_update]
            # --- 5. Rotating-frame velocity update ------------------------
            coriolis = _cross([2.0 * omega_ie_n[i] + omega_en_n[i] for i in range(3)],
                              v_eb_n)
            v_eb_n_dot = [f_ib_n[0] - coriolis[0],
                          f_ib_n[1] - coriolis[1],
                          f_ib_n[2] - coriolis[2] + g]
            # Baro damping: the height residual corrects vertical velocity
            # (K2) and updates the accel-error integrator (K3); a positive
            # residual (INS high) commands positive Down velocity.
            if meas_h_b is not None:
                baro_residual = h - baro[k]
                v_eb_n_dot[2] += K2 * baro_residual + acc_corr
                acc_corr += K3 * baro_residual * tau_i
            v_next = [v_eb_n[i] + v_eb_n_dot[i] * tau_i for i in range(3)]
            # --8<-- [end:velocity_update]

            # --8<-- [start:position_update]
            # --- 6. Curvilinear position (forward Euler — matches truth) --
            R_N, R_E = wgs84_radii(L)
            L_next = L + (v_N / (R_N + h)) * tau_i
            lam_next = lam + (v_E / ((R_E + h) * math.cos(L))) * tau_i
            h_next = h - v_D * tau_i
            if meas_h_b is not None:
                h_next -= K1 * baro_residual * tau_i
            # --8<-- [end:position_update]

        q_b_n = _quat_normalize(q_b_n_next)
        L, lam, h = L_next, lam_next, h_next
        v_N, v_E, v_D = v_next
        L_hist.append(L); lambda_hist.append(lam); h_hist.append(h)
        v_hist.append((v_N, v_E, v_D))
        q_hist.append(q_b_n)

    L_b, lambda_b, h_b = np.array(L_hist), np.array(lambda_hist), np.array(h_hist)
    v_eb_n = np.array(v_hist).reshape(M, 3)
    q_b_n = np.array(q_hist).reshape(M, 4)

    return NavSolution(_relative_position(L_b, lambda_b, h_b), L_b, lambda_b, h_b,
                       v_eb_n, q_b_n)


def _relative_position(L_b: np.ndarray, lambda_b: np.ndarray, h_b: np.ndarray) -> np.ndarray:
    """Position relative to the start point, for plotting against truth.

    The linearized curvilinear-to-metres conversion with the start point's
    radii R_N0 and R_E0.
    """
    R_N0, R_E0 = wgs84_radii(L_b[0])
    r_lb_l = np.zeros((len(L_b), 3))
    # --8<-- [start:relative_position]
    r_lb_l[1:, 0] = (L_b[1:] - L_b[0]) * (R_N0 + h_b[0])
    r_lb_l[1:, 1] = (lambda_b[1:] - lambda_b[0]) * (R_E0 + h_b[0]) * np.cos(L_b[0])
    r_lb_l[1:, 2] = -(h_b[1:] - h_b[0])
    # --8<-- [end:relative_position]
    return r_lb_l


def _strapdown_wander(meas_omega_ib_b, meas_f_ib_b, init_state, tau_i, meas_h_b,
                      baro_tau, precision) -> WanderNavSolution:
    """`strapdown_navgrade` in wander axes, step by step as its NED loop.

    A loop of its own, because the NED loop is tuned for speed and choosing
    the frame within it would slow it down. Keep the two alike: only the
    frame's rates and the position update differ.
    """
    M = len(meas_omega_ib_b)
    gyro = np.asarray(meas_omega_ib_b, dtype=float).tolist()
    accel = np.asarray(meas_f_ib_b, dtype=float).tolist()
    if meas_h_b is not None:
        baro = np.asarray(meas_h_b, dtype=float).tolist()
        K1, K2, K3 = 3.0 / baro_tau, 3.0 / baro_tau ** 2, 1.0 / baro_tau ** 3
        acc_corr = 0.0

    L_b0, lambda_b0, h_b0, v_eb_n0, q_b_n0 = init_state
    # The frame starts as NED: a wander angle of 0
    C = tuple(wander_matrix(float(L_b0), float(lambda_b0), 0.0).ravel().tolist())
    h = float(h_b0)
    v = tuple(float(x) for x in v_eb_n0)
    q_b_w = tuple(Rot.from_quat(q_b_n0).as_quat().reshape(4).tolist())
    C_hist, h_hist, v_hist, q_hist = [C], [h], [v], [q_b_w]
    alpha_prev = upsilon_prev = (0.0, 0.0, 0.0)

    for k in range(M - 1):
        v_x, v_y, v_D = v
        C_b_w = _dcm(q_b_w)
        # --- 1. The frame's rates and gravity at step k -------------------
        omega_ie_w = _earth_rate_w_scalar(C)
        omega_ew_w = _transport_rate_w_scalar(v_x, v_y, C, h)
        omega_iw_w = [omega_ie_w[i] + omega_ew_w[i] for i in range(3)]
        g = _gravity_w_scalar(C[8], h)
        coriolis = _cross([2.0 * omega_ie_w[i] + omega_ew_w[i] for i in range(3)], v)

        if precision:
            # The rates in the middle of the interval, extrapolated
            gravity_coriolis = (-coriolis[0], -coriolis[1], g - coriolis[2])
            if k == 0:
                omega_iw_prev, gravity_coriolis_prev = omega_iw_w, gravity_coriolis
            zeta = [(1.5 * omega_iw_w[i] - 0.5 * omega_iw_prev[i]) * tau_i for i in range(3)]
            gravity_coriolis_mid = [1.5 * gravity_coriolis[i] - 0.5 * gravity_coriolis_prev[i]
                                    for i in range(3)]
            omega_iw_prev, gravity_coriolis_prev = omega_iw_w, gravity_coriolis

            # Attitude
            alpha = [x * tau_i for x in gyro[k]]
            upsilon = [x * tau_i for x in accel[k]]
            q_next = _quat_mul(_quat_mul(_quat_from_rotvec([-x for x in zeta]), q_b_w),
                               _quat_from_rotvec(_coning(alpha_prev, alpha)))

            # Velocity
            dv_w = _rotate(C_b_w, _sculling(alpha_prev, upsilon_prev, alpha, upsilon))
            turn = _cross(zeta, _rotate(C_b_w, upsilon))
            v_next = [v[i] + (dv_w[i] - 0.5 * turn[i]) + gravity_coriolis_mid[i] * tau_i
                      for i in range(3)]
            if meas_h_b is not None:
                baro_residual = h - baro[k]
                v_next[2] += (K2 * baro_residual + acc_corr) * tau_i
                acc_corr += K3 * baro_residual * tau_i

            # Position: the transport rate averaged over both ends, the far
            # one at C_e^w's last column carried there to first order
            h_next = h - 0.5 * (v_D + v_next[2]) * tau_i
            turned = _cross((C[2], C[5], C[8]), omega_ew_w)
            omega_x, omega_y, _ = _transport_rate(
                v_next[0], v_next[1], C[2] + turned[0] * tau_i, C[5] + turned[1] * tau_i,
                C[8] + turned[2] * tau_i, h_next, math.sqrt)
            theta_x = 0.5 * (omega_ew_w[0] + omega_x) * tau_i
            theta_y = 0.5 * (omega_ew_w[1] + omega_y) * tau_i
            if meas_h_b is not None:
                h_next -= K1 * baro_residual * tau_i
            alpha_prev, upsilon_prev = alpha, upsilon

        else:
            # --- 2 and 3. Attitude, driven by the body rate relative to w
            omega_iw_b = _rotate_back(C_b_w, omega_iw_w)
            q_next = _quat_mul(q_b_w, _quat_from_rotvec(
                [(gyro[k][i] - omega_iw_b[i]) * tau_i for i in range(3)]))

            # --- 4 and 5. Specific force and velocity ----------------------
            f_ib_w = _rotate(C_b_w, accel[k])
            v_dot = [f_ib_w[0] - coriolis[0], f_ib_w[1] - coriolis[1],
                     f_ib_w[2] - coriolis[2] + g]
            h_next = h - v_D * tau_i
            if meas_h_b is not None:
                baro_residual = h - baro[k]
                v_dot[2] += K2 * baro_residual + acc_corr
                acc_corr += K3 * baro_residual * tau_i
                h_next -= K1 * baro_residual * tau_i
            v_next = [v[i] + v_dot[i] * tau_i for i in range(3)]

            # --- 6. Position -----------------------------------------------
            theta_x, theta_y = omega_ew_w[0] * tau_i, omega_ew_w[1] * tau_i

        C = _advance_wander_scalar(C, theta_x, theta_y)
        q_b_w = _quat_normalize(q_next)
        h, v = h_next, tuple(v_next)
        C_hist.append(C); h_hist.append(h); v_hist.append(v); q_hist.append(q_b_w)

    C_e_w = np.array(C_hist).reshape(M, 3, 3)
    v_eb_w, q_b_w = np.array(v_hist).reshape(M, 3), np.array(q_hist).reshape(M, 4)
    h_b = np.array(h_hist)

    # The same states in latitude, longitude and NED
    L_b, lambda_b, psi_nw = wander_position(C_e_w)
    lambda_b = np.unwrap(lambda_b)              # continuous, from the start's longitude
    lambda_b += 2.0 * np.pi * np.round((float(lambda_b0) - lambda_b[0]) / (2.0 * np.pi))
    cos_psi, sin_psi = np.cos(psi_nw), np.sin(psi_nw)
    v_eb_n = np.stack([cos_psi * v_eb_w[:, 0] - sin_psi * v_eb_w[:, 1],
                       sin_psi * v_eb_w[:, 0] + cos_psi * v_eb_w[:, 1], v_eb_w[:, 2]], axis=-1)
    q_b_n = (Rot.from_euler("z", psi_nw[:, None]) * Rot.from_quat(q_b_w)).as_quat()

    return WanderNavSolution(_relative_position(L_b, lambda_b, h_b), L_b, lambda_b, h_b,
                             v_eb_n, q_b_n, C_e_w=C_e_w, v_eb_w=v_eb_w, q_b_w=q_b_w,
                             psi_nw=psi_nw)
