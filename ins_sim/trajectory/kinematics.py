"""Truth trajectory: the reference motion, and what a perfect IMU measures along it.

`build_trajectory` builds a `TruthTrajectory` from a mission YAML, phase by
phase; `TruthTrajectory.from_spline` builds one by flying a spline path at
constant speed. Either way the truth carries the curvilinear position,
velocity and attitude at every sample, plus the outputs a perfect gyro
(omega_ib_b) and accelerometer (f_ib_b) would produce.

Those IMU outputs are derived as the exact inverse of the strapdown
mechanization's update, so feeding them back through the navigator
reproduces the truth to numerical precision. That zero-noise round trip
checks the consistency of the two halves; it does not measure how
accurately the mechanization integrates continuous motion. See the
[Truth trajectory & ideal IMU][truth-trajectory-ideal-imu] theory page.

A truth, or a whole mission, can also be flown in the wander-azimuth frame of
`ins_sim.core.wander`, which works at the poles:
`TruthTrajectory.from_wander_profile`.
"""

import copy
from math import ceil, cos, pi, sin, sqrt
from typing import Literal, NamedTuple

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation as Rot

from ins_sim.config.checks import (NEEDS_WANDER, ConfigError, LANDING_SECTIONS, ROLLOUT_DECEL_MPS2,
                                    check_nav_frame, flare_shape, landing_limits, read_mission)
from ins_sim.core.atmosphere import mach_to_speed
from ins_sim.core.earth_model import (
    WGS84_A, WGS84_E2, WGS84_F, wgs84_radii, earth_rate_n, transport_rate_n, normal_gravity,
)
from ins_sim.core.wander import (
    _AT_POLE, _advance_wander_scalar, _ned_states, _transport_rate, _transport_rate_w_scalar,
    earth_rate_w, transport_rate_w, wander_matrix, wander_position,
    _surface_position, meridian_convergence,
)
from ins_sim.trajectory.great_circle import _shortest_path, follow_great_circle, great_circle
from ins_sim.trajectory.spline import NEDSplinePath

# Units of the mission file, and standard gravity for turn radii.
_FT, _KT, _NM, _G0 = 0.3048, 0.514444, 1852.0, 9.80665
_SIGMA_T = 2.0                         # velocity smoothing width [s]
_TINY_TURN = np.radians(1e-6)           # a turn this small is never flown [rad]
# On a straight leg past a pole, North turns under the aircraft. Up to this
# rate the coordinated-turn bank it causes is about 1 deg at 250 kt.
_MAX_NORTH_TURN = np.radians(0.1)      # [rad/s]
# Within a metre of a pole, as cos L_b, a rhumb line is the meridian it is on.
_RHUMB_AT_POLE = 1.6e-7


# =========================================================================
# 1. Navigation-grade truth trajectory
# =========================================================================
V_HOLD_HEADING = 1.0   # below this horizontal speed [m/s] the heading is held


class LandingGate(NamedTuple):
    """The decision-height gate of one landing, and the limits it is judged by there.

    The gate is the point on the final where the glide path is the decision
    height above the threshold. Its aim point is where the glide path meets
    the runway, short of the touchdown, as the flare floats beyond it.

    Attributes:
        phase: Index in the mission's `phases` of the landing.
        label: The landing's label on one line, or None without one or
            when it is blank.
        t: Time the truth passes the gate [s], between two samples.
        heading: True heading of the final and the runway [rad]. For a truth
            in wander axes, the final's at the gate, which close to a pole is
            not the runway's.
        distance: Ground distance from the gate to the aim point [m].
        height: Height of the gate above the aim point [m].
        azimuth_limit: Largest azimuth error, either side [rad].
        elevation_limit: Largest elevation error, above or below [rad].
    """

    phase: int
    label: str | None
    t: float
    heading: float
    distance: float
    height: float
    azimuth_limit: float
    elevation_limit: float


def _euler_from_velocity(v_eb_n, tau_i, g_ref, edge_order=1):
    """Derives roll/pitch/heading Euler angles from a NED velocity profile.

    Heading and pitch come directly from the velocity direction; roll
    is back-solved from the coordinated-turn condition tan(phi_nb) =
    v_h·psi_dot / g, so that the resulting attitude matches what a
    constant-altitude, slip-free turn would produce.

    Below `V_HOLD_HEADING` the velocity's direction says little about the
    heading, and nothing at a standstill, so the heading is held from the
    last sample above it. Samples before the first one above it take
    that sample's heading.

    Args:
        v_eb_n: Velocity resolved in NED, shape (M, 3) [m/s].
        tau_i: Sample interval [s].
        g_ref: Reference local gravity used in the coordinated-turn
            bank-angle formula [m/s²].
        edge_order: Accuracy order of the heading-rate differences at the
            two end samples (`numpy.gradient`). Defaults to 1.

    Returns:
        numpy.ndarray: Euler angles [phi_nb (roll), theta_nb (pitch),
            psi_nb (heading)], shape (M, 3) [rad].
    """
    # --8<-- [start:attitude_from_velocity]
    v_h   = np.linalg.norm(v_eb_n[:, :2], axis=1)
    moving = v_h >= V_HOLD_HEADING
    # Index of the last moving sample at or before each one (the first
    # moving sample for those before it), to hold the heading from
    last = np.maximum.accumulate(np.where(moving, np.arange(len(v_h)), 0))
    if moving.any():
        last = np.where(np.arange(len(v_h)) < np.argmax(moving), np.argmax(moving), last)
    psi   = np.unwrap(np.arctan2(v_eb_n[last, 1], v_eb_n[last, 0]))
    theta = np.arctan2(-v_eb_n[:, 2], np.maximum(v_h, 1e-6))
    psi_dot = np.gradient(psi, tau_i, edge_order=edge_order)
    phi   = np.arctan2(v_h * psi_dot, g_ref)
    # --8<-- [end:attitude_from_velocity]
    return np.column_stack([phi, theta, psi])


def _radii(L_b: float) -> tuple[float, float]:
    """Meridian and transverse radii (R_N, R_E) at one latitude, in plain floats.

    The same formulas as `wgs84_radii`, without NumPy's per-call overhead.
    """
    den = sqrt(1.0 - WGS84_E2 * sin(L_b) ** 2)
    return WGS84_A * (1.0 - WGS84_E2) / den ** 3, WGS84_A / den


def _gamma_apply(psi: np.ndarray, x: np.ndarray) -> np.ndarray:
    """Applies the mean of exp([s·psi ×]) over s in [0, 1] to x, row by row.

    That mean is I + a·[psi ×] + b·[psi ×]², with a = (1 − cos θ)/θ² and
    b = (θ − sin θ)/θ³, θ = |psi|; small angles use the series.
    """
    theta2 = np.einsum('ij,ij->i', psi, psi)[:, None]
    theta = np.sqrt(theta2)
    small = theta < 1e-4
    safe = np.where(small, 1.0, theta)
    a = np.where(small, 0.5 - theta2 / 24.0, (1.0 - np.cos(safe)) / safe ** 2)
    b = np.where(small, 1.0 / 6.0 - theta2 / 120.0, (safe - np.sin(safe)) / safe ** 3)
    psi_x = np.cross(psi, x)
    return x + a * psi_x + b * np.cross(psi, psi_x)


def _inverse_imu(v_eb_n, C_b_n, omega_ie_n, omega_en_n, g, tau_i):
    """The IMU outputs that the basic strapdown update turns back into the motion.

    n is the frame the navigator works in: NED, or the wander-azimuth frame,
    whose equations are the same.

    Args:
        v_eb_n: Velocity, shape (M, 3) [m/s].
        C_b_n: Body-to-n attitude, a stack of M rotations.
        omega_ie_n: Earth rate, shape (M, 3) [rad/s].
        omega_en_n: Transport rate, shape (M, 3) [rad/s].
        g: Gravity, shape (M,) [m/s²].
        tau_i: Sample interval [s].

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (omega_ib_b, f_ib_b), each of
            shape (M, 3).
    """
    # Consistent with strapdown_navgrade's forward-Euler recursion:
    #   omega_ib_b[k] = exact discrete rotation vector C[k]→C[k+1] / tau_i
    #                   plus Earth/transport rate in body axes
    #   f_ib_b[k]     = forward-difference specific force in n,
    #                   rotated to body axes:
    #                     f_ib_n[k] = (v[k+1]-v[k])/tau_i + Coriolis[k] - g[k]
    M = len(v_eb_n)
    C_n_b = C_b_n.inv()
    g_b_n = np.zeros((M, 3)); g_b_n[:, 2] = g

    # --8<-- [start:truth_specific_force]
    v_eb_n_rate = np.empty((M, 3))
    v_eb_n_rate[:-1] = (v_eb_n[1:] - v_eb_n[:-1]) / tau_i
    v_eb_n_rate[-1]  = v_eb_n_rate[-2]
    f_ib_n = v_eb_n_rate + np.cross(2.0 * omega_ie_n + omega_en_n, v_eb_n) - g_b_n
    f_ib_b = C_n_b.apply(f_ib_n)
    # --8<-- [end:truth_specific_force]

    # --8<-- [start:truth_angular_rate]
    dC_b = C_b_n[:-1].inv() * C_b_n[1:]                  # C_b(k+1)^b(k)
    omega_nb_b_fwd = dC_b.as_rotvec() / tau_i            # (M-1, 3)
    omega_nb_b = np.vstack([omega_nb_b_fwd, omega_nb_b_fwd[-1:]])
    omega_ib_b = omega_nb_b + C_n_b.apply(omega_ie_n + omega_en_n)
    # --8<-- [end:truth_angular_rate]
    return omega_ib_b, f_ib_b


def _integrating_imu(v_eb_n, C_b_n, omega_ie_n, omega_en_n, g, tau_i, oversample):
    """The average outputs of an integrating IMU over each interval tau_i.

    As `_inverse_imu`, but the motion is sampled `oversample` times per
    interval, over whole intervals, and is continuous between the samples.
    """
    tau_f = tau_i / oversample
    n_fine = len(v_eb_n)
    n_out = (n_fine - 1) // oversample + 1
    C_n_b = C_b_n[:-1].inv()
    omega_in_n = omega_ie_n + omega_en_n
    g_b_n = np.zeros((n_fine, 3)); g_b_n[:, 2] = g

    # Between profile samples j and j+1 the body turns relative to n
    # at the constant rate omega_nb_b, and the specific force in n,
    # f_ib_n, is constant. Over that sub-interval the gyro and the
    # accelerometer therefore integrate
    #   omega_nb_b·tau_f + ∫ C_n^b(t) dt · omega_in_n
    #   ∫ C_n^b(t) dt · f_ib_n,
    # with ∫ C_n^b(t) dt = tau_f·Gamma(−phi)·C_n^b(j), phi = omega_nb_b·tau_f.
    # Coriolis, gravity and omega_in_n change along the interval, so they
    # take the mean of their end values, as the trapezoidal position does.
    # --8<-- [start:integrated_imu]
    phi = (C_b_n[:-1].inv() * C_b_n[1:]).as_rotvec()     # (n_fine-1, 3)
    coriolis_minus_g = np.cross(omega_ie_n + omega_in_n, v_eb_n) - g_b_n
    f_ib_n = ((v_eb_n[1:] - v_eb_n[:-1]) / tau_f
              + 0.5 * (coriolis_minus_g[:-1] + coriolis_minus_g[1:]))
    omega_in_mid = 0.5 * (omega_in_n[:-1] + omega_in_n[1:])
    alpha_fine = phi + tau_f * _gamma_apply(-phi, C_n_b.apply(omega_in_mid))
    upsilon_fine = tau_f * _gamma_apply(-phi, C_n_b.apply(f_ib_n))
    alpha = alpha_fine.reshape(n_out - 1, oversample, 3).sum(axis=1)
    upsilon = upsilon_fine.reshape(n_out - 1, oversample, 3).sum(axis=1)
    # --8<-- [end:integrated_imu]
    # The last sample has no interval after it; repeat the one before.
    return np.vstack([alpha, alpha[-1:]]) / tau_i, np.vstack([upsilon, upsilon[-1:]]) / tau_i


def _whole_intervals(profile, oversample):
    """The profile's samples up to the end of its last whole IMU interval."""
    if oversample < 1:
        raise ValueError("oversample must be a positive integer")
    return np.asarray(profile, dtype=float)[:(len(profile) - 1) // oversample * oversample + 1]


def _rotation_from_euler(euler):
    """Body-to-frame rotations from Euler angles [roll, pitch, heading], shape (M, 3) [rad]."""
    # --8<-- [start:attitude_from_euler]
    return Rot.from_euler('ZYX', np.column_stack([euler[:, 2], euler[:, 1], euler[:, 0]]))
    # --8<-- [end:attitude_from_euler]


def _wander_axes(v_N, v_E, D_13, D_23):
    """A horizontal NED velocity in wander axes, from the last column of C_e^w.

    That column's first two terms are cos L_b times cos psi_nw and
    -sin psi_nw. At a pole, North is taken along the frame's x axis.
    """
    cos_L = sqrt(D_13 * D_13 + D_23 * D_23)
    if cos_L < _AT_POLE:
        return v_N, v_E
    cos_psi, sin_psi = D_13 / cos_L, -D_23 / cos_L
    return cos_psi * v_N + sin_psi * v_E, cos_psi * v_E - sin_psi * v_N


def _fly_wander(profile, L_b0, lambda_b0, h_b0, tau, trapezoidal, from_ned):
    """Integrates a velocity profile to a position in the wander-azimuth frame.

    Forward Euler, step by step as the basic navigator, or the trapezoidal
    rule, for a velocity that changes linearly between samples.

    Args:
        profile: Velocity, shape (N, 3) [m/s], in wander axes, or in NED
            when `from_ned`; it is then turned through the wander angle on
            the way.
        L_b0: Geodetic latitude of the first sample [rad].
        lambda_b0: Its longitude [rad].
        h_b0: Its geodetic height [m].
        tau: Sample interval [s].
        trapezoidal: Whether to use the trapezoidal rule.
        from_ned: Whether the profile is in NED.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray, numpy.ndarray]: (C_e_w, h_b,
            v_eb_w) at every sample, of shapes (N, 3, 3), (N,) and (N, 3).
    """
    # The frame starts as NED: a wander angle of 0
    C = tuple(wander_matrix(L_b0, lambda_b0, 0.0).ravel().tolist())
    h = float(h_b0)
    (v_x, v_y, v_D), *rest = np.asarray(profile, dtype=float).tolist()
    C_hist, h_hist, v_hist = [C], [h], [(v_x, v_y, v_D)]
    for a, b, down in rest:                       # the velocity at the step's end
        omega_x, omega_y, _ = _transport_rate_w_scalar(v_x, v_y, C, h)
        if trapezoidal:
            h -= 0.5 * (v_D + down) * tau
            # The far end's rate, at C_e^w's last column carried there to first order
            D_13 = C[2] - C[8] * omega_y * tau
            D_23 = C[5] + C[8] * omega_x * tau
            D_33 = C[8] + (C[2] * omega_y - C[5] * omega_x) * tau
            v_x, v_y = _wander_axes(a, b, D_13, D_23) if from_ned else (a, b)
            end_x, end_y, _ = _transport_rate(v_x, v_y, D_13, D_23, D_33, h, sqrt)
            omega_x, omega_y = 0.5 * (omega_x + end_x), 0.5 * (omega_y + end_y)
        else:
            h -= v_D * tau
        C = _advance_wander_scalar(C, omega_x * tau, omega_y * tau)
        v_x, v_y = _wander_axes(a, b, C[2], C[5]) if from_ned else (a, b)
        v_D = down
        C_hist.append(C); h_hist.append(h); v_hist.append((v_x, v_y, v_D))
    return np.array(C_hist).reshape(-1, 3, 3), np.array(h_hist), np.array(v_hist)


class TruthTrajectory:
    """Truth state derived from a raw kinematic profile, consistent with rotating-Earth navigation kinematics.

    Computed at every sample (Groves notation):

    - Position relative to the start point, r_lb^l (linearized geodetic
      reprojection, so it is directly comparable to the strapdown output).
    - Velocity v_eb^n (input) and its time derivative (numerical).
    - Curvilinear position (L_b, lambda_b, h_b), integrated from the start.
    - Euler angles (input).
    - Angular rate omega_ib^b that a perfect gyro would output. This
      includes Earth rate and transport rate, resolved in body axes, via
      the exact discrete body-to-NED rotation.
    - Specific force f_ib^b that a perfect accelerometer would output,
      derived from the forward-difference rotating-frame velocity
      equation so that a forward-Euler strapdown recovers the truth
      exactly.

    A truth flown in the wander-azimuth frame w, from `from_wander_profile`
    or `from_spline`, has the same attributes, and also the states in w.
    Those stay smooth across a pole, where the longitude, the heading and
    the North and East components jump. `r_lb_l` has no jump either: here it
    is the distance over the surface from the start. Its IMU outputs are the exact
    inverse of the basic update in wander axes, so give the navigator the
    truth's `nav_frame`. With `oversample`, either frame will do.

    Attributes:
        tau_i (float): Sample interval [s].
        t (numpy.ndarray): Time vector, shape (M,) [s].
        r_lb_l (numpy.ndarray): Position relative to the start point,
            resolved in the start point's NED axes, shape (M, 3) [m].
        v_eb_n (numpy.ndarray): Velocity of the body relative to the
            Earth, resolved in NED, shape (M, 3) [m/s].
        v_eb_n_dot (numpy.ndarray): Time derivative of v_eb_n (central
            differences, diagnostic only), shape (M, 3) [m/s²]. In a wander
            truth, the derivative of v_eb_w, resolved in NED.
        L_b (numpy.ndarray): Geodetic latitude, shape (M,) [rad].
        lambda_b (numpy.ndarray): Longitude, shape (M,) [rad].
        h_b (numpy.ndarray): Geodetic height, shape (M,) [m].
        euler_nb (numpy.ndarray): Euler angles [phi_nb (roll), theta_nb
            (pitch), psi_nb (heading)], shape (M, 3) [rad].
        C_b_n (scipy.spatial.transform.Rotation): Body-to-NED attitude
            C_b^n, vectorized over all M samples.
        omega_ib_b (numpy.ndarray): Truth gyro output omega_ib^b, shape
            (M, 3) [rad/s].
        f_ib_b (numpy.ndarray): Truth accelerometer output f_ib^b, shape
            (M, 3) [m/s²].
        g (numpy.ndarray): Local gravity magnitude g(L_b, h_b), shape
            (M,) [m/s²].
        oversample (int | None): Profile samples per IMU interval for
            integrated IMU outputs, or None for the exact inverse of the
            basic strapdown update.
        landings (tuple[LandingGate, ...]): The gate of each landing, in
            the order flown, when a mission with landings built the truth;
            otherwise empty.
        nav_frame (str): The frame the truth was flown in: "ned" or
            "wander".
        C_e_w (numpy.ndarray | None): The horizontal position in a wander
            truth: the matrix that turns ECEF into wander components, shape
            (M, 3, 3). None in NED, like the four below.
        v_eb_w (numpy.ndarray | None): Velocity resolved in wander axes,
            shape (M, 3) [m/s].
        euler_wb (numpy.ndarray | None): Euler angles relative to the
            wander axes, the heading from their x axis, shape (M, 3) [rad].
        C_b_w (scipy.spatial.transform.Rotation | None): Body-to-wander
            attitude C_b^w.
        psi_nw (numpy.ndarray | None): Wander angle, from North to the
            frame's x axis, clockwise seen from above, shape (M,) [rad]. It
            starts at 0. At a pole, North is along the start's meridian.
    """
    landings: tuple[LandingGate, ...] = ()
    nav_frame: str = "ned"
    C_e_w: np.ndarray | None = None
    v_eb_w: np.ndarray | None = None
    euler_wb: np.ndarray | None = None
    C_b_w: Rot | None = None
    psi_nw: np.ndarray | None = None

    def __init__(self, pos_profile: np.ndarray, v_eb_n: np.ndarray,
                 euler_nb: np.ndarray, tau_i: float,
                 L_b0_deg: float = 38.97, lambda_b0_deg: float = -76.49,
                 h_b0: float = 100.0, oversample: int | None = None):
        """Builds the truth trajectory from raw position/velocity/Euler-angle profiles.

        Args:
            pos_profile: Raw NED position profile, shape (M, 3) [m]. Only
                used to determine the sample count; the exposed `r_lb_l`
                attribute is recomputed from the integrated curvilinear
                position (see class docstring).
            v_eb_n: Velocity profile resolved in NED, shape (M, 3) [m/s].
            euler_nb: Euler angles [roll, pitch, heading], shape (M, 3)
                [rad].
            tau_i: Sample interval [s].
            L_b0_deg: Initial geodetic latitude [deg]. Defaults to 38.97.
            lambda_b0_deg: Initial longitude [deg]. Defaults to -76.49.
            h_b0: Initial geodetic height [m]. Defaults to 100.0.
            oversample: When None (the default) the IMU outputs are the
                exact inverse of the basic strapdown update, as described
                above. When an integer M, the profiles are sampled M times
                per IMU interval, at tau_i/M, and the truth is the continuous
                motion through them: the body turns at a constant rate and
                the velocity changes at a constant rate between profile
                samples. The IMU outputs are the averages of omega_ib^b and
                f_ib^b over each interval tau_i, as an integrating IMU
                reports them, and the states are kept every M-th sample.
        """
        if oversample is not None:
            self._init_integrating(v_eb_n, euler_nb, tau_i, int(oversample),
                                   np.deg2rad(L_b0_deg), np.deg2rad(lambda_b0_deg), h_b0)
            return
        self.oversample = None
        self.tau_i = tau_i
        L_b0 = np.deg2rad(L_b0_deg)
        lambda_b0 = np.deg2rad(lambda_b0_deg)

        M = len(pos_profile)
        self.t = np.arange(M) * tau_i
        self.v_eb_n = v_eb_n
        self.v_eb_n_dot = np.gradient(v_eb_n, tau_i, axis=0)
        self.euler_nb = euler_nb

        # ---- Curvilinear position by integration --------------------------
        # Integrate (L_b, lambda_b, h_b) using current radii of curvature.
        # Inherently sequential (L_b[k+1] depends on L_b[k]), so this stays
        # a loop.
        # --8<-- [start:truth_position]
        L_b = np.zeros(M); lambda_b = np.zeros(M); h_b = np.zeros(M)
        L_b[0], lambda_b[0], h_b[0] = L_b0, lambda_b0, h_b0
        for k in range(M - 1):
            R_N, R_E = wgs84_radii(L_b[k])
            L_b[k+1] = L_b[k] + (v_eb_n[k, 0] / (R_N + h_b[k])) * tau_i
            lambda_b[k+1] = lambda_b[k] + (v_eb_n[k, 1] /
                                           ((R_E + h_b[k]) * np.cos(L_b[k]))) * tau_i
            h_b[k+1] = h_b[k] - v_eb_n[k, 2] * tau_i
        # --8<-- [end:truth_position]
        self.L_b, self.lambda_b, self.h_b = L_b, lambda_b, h_b

        self.C_b_n = _rotation_from_euler(euler_nb)          # (M,) rotations
        self.g = normal_gravity(L_b, h_b)                    # (M,)
        self.omega_ib_b, self.f_ib_b = _inverse_imu(
            v_eb_n, self.C_b_n, earth_rate_n(L_b), transport_rate_n(v_eb_n, L_b, h_b),
            self.g, tau_i)
        self.r_lb_l = self._relative_position(L_b0, lambda_b0, h_b0)

    def _relative_position(self, L_b0, lambda_b0, h_b0):
        """The position relative to the start point, r_lb_l.

        It goes through the same linearized geodetic formula as
        strapdown_navgrade's, so error = estimated r_lb_l - truth.r_lb_l
        measures actual navigation error rather than flat-earth vs.
        curved-earth bias.
        """
        R_N0, R_E0 = wgs84_radii(L_b0)
        r_lb_l = np.zeros((len(self.L_b), 3))
        r_lb_l[:, 0] = (self.L_b - L_b0) * (R_N0 + h_b0)
        r_lb_l[:, 1] = (self.lambda_b - lambda_b0) * (R_E0 + h_b0) * np.cos(L_b0)
        r_lb_l[:, 2] = -(self.h_b - h_b0)
        return r_lb_l

    def _init_integrating(self, v_eb_n, euler_nb, tau_i, oversample, L_b0,
                          lambda_b0, h_b0):
        """Builds the truth from profiles sampled at tau_i/oversample, with integrated IMU outputs."""
        v_eb_n = _whole_intervals(v_eb_n, oversample)
        euler_nb = _whole_intervals(euler_nb, oversample)
        self.oversample = oversample
        self.tau_i = tau_i
        tau_f = tau_i / oversample
        n_fine = len(v_eb_n)

        # ---- Curvilinear position: trapezoidal rule, since the velocity
        # changes linearly between profile samples ------------------------
        # The loop runs on plain floats: it can be millions of steps long.
        v_N, v_E, v_D = v_eb_n.T.tolist()
        L = [L_b0]; lam = [lambda_b0]; h = [h_b0]
        R_N, R_E = (float(r) for r in wgs84_radii(L_b0))
        # --8<-- [start:fine_position]
        for j in range(n_fine - 1):
            h.append(h[j] - 0.5 * (v_D[j] + v_D[j+1]) * tau_f)
            # Radii at a predicted endpoint latitude keep the update second order.
            L_pred = L[j] + v_N[j] / (R_N + h[j]) * tau_f
            R_N_next, R_E_next = _radii(L_pred)
            L.append(L[j] + 0.5 * (v_N[j] / (R_N + h[j])
                                   + v_N[j+1] / (R_N_next + h[j+1])) * tau_f)
            lam.append(lam[j] + 0.5 * (v_E[j] / ((R_E + h[j]) * cos(L[j]))
                                       + v_E[j+1] / ((R_E_next + h[j+1]) * cos(L[j+1]))) * tau_f)
            R_N, R_E = _radii(L[j+1])
        # --8<-- [end:fine_position]
        L_b, lambda_b, h_b = np.array(L), np.array(lam), np.array(h)

        C_b_n = _rotation_from_euler(euler_nb)
        g = normal_gravity(L_b, h_b)
        self.omega_ib_b, self.f_ib_b = _integrating_imu(
            v_eb_n, C_b_n, earth_rate_n(L_b), transport_rate_n(v_eb_n, L_b, h_b), g,
            tau_i, oversample)

        # ---- States at the IMU interval -----------------------------------
        keep = slice(None, None, oversample)
        self.v_eb_n = v_eb_n[keep]
        self.t = np.arange(len(self.v_eb_n)) * tau_i
        self.v_eb_n_dot = np.gradient(v_eb_n, tau_f, axis=0)[keep]
        self.euler_nb = euler_nb[keep]
        self.L_b, self.lambda_b, self.h_b = L_b[keep], lambda_b[keep], h_b[keep]
        self.C_b_n = C_b_n[keep]
        self.g = g[keep]
        self.r_lb_l = self._relative_position(L_b0, lambda_b0, h_b0)

    @classmethod
    def from_wander_profile(cls, v_eb_w: np.ndarray, tau_i: float,
                            L_b0_deg: float = 38.97, lambda_b0_deg: float = -76.49,
                            h_b0: float = 100.0, euler_wb: np.ndarray | None = None,
                            oversample: int | None = None) -> "TruthTrajectory":
        """Builds a truth trajectory from a velocity profile in wander axes.

        It works anywhere on the Earth, the poles included. The axes start
        out as North, East and Down, and are then carried along without
        turning about Down, so a constant velocity flies straight on.

        The Monte Carlo and covariance analyses still work in NED, so they
        can't use such a truth near a pole.

        Args:
            v_eb_w: Velocity profile resolved in wander axes, shape (M, 3)
                [m/s].
            tau_i: Sample interval [s].
            L_b0_deg: Initial geodetic latitude [deg], from -90 to 90.
                Defaults to 38.97.
            lambda_b0_deg: Initial longitude [deg]. At a pole, it is the
                meridian that the x axis starts along: at the North Pole
                it points away from that meridian, across the pole, and at
                the South Pole along it. Defaults to -76.49.
            h_b0: Initial geodetic height [m]. Defaults to 100.0.
            euler_wb: Euler angles [roll, pitch, heading] relative to the
                wander axes, shape (M, 3) [rad]. When None, the attitude
                follows the velocity, and every turn is coordinated.
            oversample: Profile samples per IMU interval for an integrating
                IMU, with the profiles sampled at tau_i/oversample; see
                `TruthTrajectory`. Defaults to None.

        Returns:
            TruthTrajectory: Truth trajectory, with its wander-frame states.

        Raises:
            ValueError: If the latitude is out of range, the profile is
                shorter than one IMU interval, or `euler_wb` has another
                number of rows.

        Examples:
            Straight across the North Pole at 100 m/s, from 1 km before it:

            >>> import numpy as np
            >>> from ins_sim.trajectory.kinematics import TruthTrajectory
            >>> north = np.tile([100.0, 0.0, 0.0], (201, 1))
            >>> truth = TruthTrajectory.from_wander_profile(
            ...     north, tau_i=0.1, L_b0_deg=90.0 - np.rad2deg(1000.0 / 6.4e6),
            ...     lambda_b0_deg=20.0)
            >>> [round(float(np.rad2deg(x))) % 360 for x in truth.lambda_b[[0, -1]]]
            [20, 200]
            >>> [round(float(v)) for v in truth.v_eb_n[[0, -1], 0]]     # now flying South
            [100, -100]
        """
        return cls._in_wander_axes(v_eb_w, euler_wb, tau_i, L_b0_deg, lambda_b0_deg, h_b0,
                                   oversample, from_ned=False)

    @classmethod
    def _in_wander_axes(cls, profile, euler_wb, tau_i, L_b0_deg, lambda_b0_deg, h_b0,
                        oversample, from_ned):
        """Builds a wander truth from a velocity in wander axes, or in NED when `from_ned`."""
        L_b0, lambda_b0 = float(np.deg2rad(L_b0_deg)), float(np.deg2rad(lambda_b0_deg))
        if not abs(L_b0) <= pi / 2:
            raise ValueError(f"L_b0_deg must be from -90 to 90, not {L_b0_deg!r}")
        if euler_wb is not None and len(euler_wb) != len(profile):
            raise ValueError("euler_wb needs one row per row of the velocity profile")
        oversample = None if oversample is None else int(oversample)
        step = 1 if oversample is None else oversample
        profile = _whole_intervals(profile, step)
        if len(profile) <= step:
            raise ValueError("the velocity profile is shorter than one IMU interval: "
                             f"it needs at least {step + 1} rows")
        tau_p = tau_i / step
        C_e_w, h_b, v_eb_w = _fly_wander(profile, L_b0, lambda_b0, h_b0, tau_p,
                                         trapezoidal=oversample is not None, from_ned=from_ned)
        if euler_wb is None:
            euler_wb = _euler_from_velocity(v_eb_w, tau_p, normal_gravity(L_b0, h_b0),
                                            # second-order differences need three samples
                                            edge_order=(1 if oversample is None
                                                        or len(v_eb_w) < 3 else 2))
        else:
            euler_wb = _whole_intervals(euler_wb, step)

        L_b, lambda_b, psi_nw, v_eb_n = _ned_states(C_e_w, v_eb_w, lambda_b0)
        C_b_w = _rotation_from_euler(euler_wb)
        g = normal_gravity(L_b, h_b)
        rates = earth_rate_w(C_e_w), transport_rate_w(v_eb_w, C_e_w, h_b), g, tau_i
        truth = cls.__new__(cls)
        truth.nav_frame, truth.tau_i, truth.oversample = "wander", tau_i, oversample
        if oversample is None:
            truth.omega_ib_b, truth.f_ib_b = _inverse_imu(v_eb_w, C_b_w, *rates)
        else:
            truth.omega_ib_b, truth.f_ib_b = _integrating_imu(v_eb_w, C_b_w, *rates, oversample)

        keep = slice(None, None, step)
        C_w_n = Rot.from_euler("z", psi_nw[keep][:, None])
        truth.C_e_w, truth.v_eb_w, truth.euler_wb = C_e_w[keep], v_eb_w[keep], euler_wb[keep]
        truth.C_b_w, truth.psi_nw = C_b_w[keep], psi_nw[keep]
        truth.L_b, truth.lambda_b, truth.h_b = L_b[keep], lambda_b[keep], h_b[keep]
        truth.g, truth.v_eb_n = g[keep], v_eb_n[keep]
        truth.t = np.arange(len(truth.h_b)) * tau_i
        truth.v_eb_n_dot = C_w_n.apply(np.gradient(v_eb_w, tau_p, axis=0)[keep])
        truth.C_b_n = C_w_n * truth.C_b_w
        truth.euler_nb = truth.euler_wb.copy()
        truth.euler_nb[:, 2] = np.unwrap(truth.euler_wb[:, 2] + truth.psi_nw)
        truth.r_lb_l = _surface_position(truth.L_b, truth.lambda_b, truth.h_b)
        return truth

    @classmethod
    def from_spline(cls, path: NEDSplinePath, speed: float, tau_i: float,
                     L_b0_deg: float = 38.97, lambda_b0_deg: float = -76.49,
                     h_b0: float = 100.0,
                     oversample: int | None = None,
                     nav_frame: Literal["ned", "wander"] = "ned") -> "TruthTrajectory":
        """Builds a truth trajectory by traversing a spline path at constant speed.

        Args:
            path: NED spline path to traverse.
            speed: Along-path speed [m/s], assumed constant.
            tau_i: Sample interval [s].
            L_b0_deg: Initial geodetic latitude [deg]. Defaults to 38.97.
            lambda_b0_deg: Initial longitude [deg]. Defaults to -76.49.
            h_b0: Initial geodetic height [m]. Defaults to 100.0.
            oversample: Profile samples per IMU interval for an integrating
                IMU; see `TruthTrajectory`. Defaults to None. When set, the
                path stops at the last whole profile step, up to one step
                short of its end.
            nav_frame: The frame to fly the truth in, "ned" or "wander": the
                one that the navigator will use. The path's velocity is
                along North and East either way, so near a pole the path
                bends with them; use `from_wander_profile` there. Defaults
                to "ned".

        Returns:
            TruthTrajectory: Truth trajectory over the spline.

        Raises:
            ValueError: If `nav_frame` is not one of the two.

        Examples:
            A 5 km leg flown due north at 100 m/s:

            >>> from ins_sim.trajectory.kinematics import TruthTrajectory
            >>> from ins_sim.trajectory.spline import NEDSplinePath
            >>> path = NEDSplinePath([[0.0, 0.0, 0.0], [5000.0, 0.0, 0.0]])
            >>> truth = TruthTrajectory.from_spline(path, speed=100.0, tau_i=0.1)
            >>> [round(float(v), 6) for v in truth.v_eb_n[100]]
            [100.0, 0.0, 0.0]
        """
        if nav_frame not in ("ned", "wander"):
            raise ValueError(f"Unknown nav_frame: {nav_frame!r}")
        T = path.length / speed
        tau_p = tau_i / (oversample or 1)                  # profile interval
        if oversample is None:
            t = np.arange(0.0, T + tau_p, tau_p)
        else:
            # Drop the partial last interval: clamping it reverses the velocity.
            t = np.arange(int(np.floor(T / tau_p + 1e-9)) + 1) * tau_p
        s_of_t = np.minimum(speed * t, path.length)
        pos_profile = path.position(s_of_t)
        # An oversampled truth is integrated sample by sample, so first-order
        # differences at the ends would show up as a jump in roll there.
        edge_order = 1 if oversample is None else 2
        v_eb_n = np.gradient(pos_profile, tau_p, axis=0, edge_order=edge_order)
        if nav_frame == "wander":
            return cls._in_wander_axes(v_eb_n, None, tau_i, L_b0_deg, lambda_b0_deg, h_b0,
                                       oversample, from_ned=True)
        # Coordinated-turn bank uses local gravity at the start; for short
        # trajectories using a mean g is well within the rounding error
        # of the heading-rate derivative itself.
        g_ref = normal_gravity(np.deg2rad(L_b0_deg), h_b0)
        euler_nb = _euler_from_velocity(v_eb_n, tau_p, g_ref, edge_order)
        return cls(pos_profile, v_eb_n, euler_nb, tau_i,
                   L_b0_deg=L_b0_deg, lambda_b0_deg=lambda_b0_deg, h_b0=h_b0,
                   oversample=oversample)


# =========================================================================
# 2. Phase helpers
# =========================================================================

def _ground_roll(hdg_deg, v_final, run_len, dt, entry=None):
    """Generates a constant-acceleration ground-roll (takeoff run) segment.

    Args:
        hdg_deg: Ground-roll heading [deg].
        v_final: Speed at end of roll [m/s].
        run_len: Ground-roll distance [m].
        dt: Sample interval [s].
        entry: NED position at rest where it starts, shape (3,) [m].
            Defaults to None, the origin.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (pos, vel), NED position
            and velocity arrays, each shape (N, 3).
    """
    entry = np.zeros(3) if entry is None else np.asarray(entry, dtype=float)
    a     = v_final ** 2 / (2.0 * run_len)
    t_end = v_final / a
    N     = max(2, int(t_end / dt) + 1)
    t_    = np.arange(N) * dt
    spd   = np.minimum(a * t_, v_final)
    dist  = np.where(t_ >= t_end, run_len, 0.5 * a * t_ ** 2)
    hdg   = np.deg2rad(hdg_deg)
    pos   = np.tile(entry, (N, 1))
    pos[:, 0] += dist * np.cos(hdg)
    pos[:, 1] += dist * np.sin(hdg)
    vel   = np.zeros((N, 3))
    vel[:, 0] = spd * np.cos(hdg)
    vel[:, 1] = spd * np.sin(hdg)
    return pos, vel


def _rollout(entry, hdg_deg, speed, decel, dt):
    """Slows from touchdown to a stop on the runway, at a steady deceleration.

    The deceleration is trimmed so the stop falls on a whole sample.

    Args:
        entry: NED position at touchdown, shape (3,) [m].
        hdg_deg: Heading [deg], held.
        speed: Speed at touchdown, along the runway [m/s].
        decel: Deceleration [m/s²].
        dt: Sample interval [s].

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (pos, vel), NED position
            and velocity arrays, each shape (N, 3), at rest at the end.
    """
    # --8<-- [start:rollout]
    steps = max(round(speed / (decel * dt)), 1)
    v = speed * (1.0 - np.arange(steps + 1) / steps)
    s = np.concatenate([[0.0], np.cumsum(v[:-1] * dt)])   # the truth steps v forward
    # --8<-- [end:rollout]
    hdg = np.radians(hdg_deg)
    pos = np.column_stack([entry[0] + s * np.cos(hdg), entry[1] + s * np.sin(hdg),
                           np.full_like(s, entry[2])])
    vel = np.column_stack([v * np.cos(hdg), v * np.sin(hdg), np.zeros_like(v)])
    return pos, vel


def _climb(entry, hdg_deg, speed, alt_ned_start, alt_ned_end, pitch_deg=10.0, dt=0.1):
    """Generates a constant-pitch, constant-speed climb (or descent) segment.

    The segment climbs or descends toward alt_ned_end, whichever way it
    lies, at a flight-path angle of |pitch_deg|.

    Args:
        entry: Entry NED position, shape (3,) [m].
        hdg_deg: Ground-track heading [deg].
        speed: Airspeed along the climb path [m/s].
        alt_ned_start: Starting NED Down coordinate [m].
        alt_ned_end: Ending NED Down coordinate [m].
        pitch_deg: Flight-path angle γ [deg]; only its magnitude is
            used. Defaults to 10.0.
        dt: Sample interval [s]. Defaults to 0.1.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (pos, vel), NED position
            and velocity arrays, each shape (N, 3). The Down component
            of velocity is negative while climbing and positive while
            descending.
    """
    hdg   = np.deg2rad(hdg_deg)
    gamma = np.deg2rad(abs(pitch_deg))
    dur   = abs(alt_ned_end - alt_ned_start) / (speed * np.sin(gamma))
    steps = round(dur / dt)
    if steps == 0:                      # less than half a step to go
        return np.array([entry], dtype=float), np.zeros((1, 3))
    speed = speed * dur / (steps * dt)  # end on the altitude, on a sample
    v_h   = speed * np.cos(gamma)
    # Down < 0 while climbing, > 0 while descending
    v_d   = np.sign(alt_ned_end - alt_ned_start) * speed * np.sin(gamma)
    N     = steps + 1
    t_    = np.arange(N) * dt
    pos   = np.zeros((N, 3))
    pos[:, 0] = entry[0] + v_h * np.cos(hdg) * t_
    pos[:, 1] = entry[1] + v_h * np.sin(hdg) * t_
    pos[:, 2] = alt_ned_start + v_d * t_
    vel   = np.tile([v_h * np.cos(hdg), v_h * np.sin(hdg), v_d], (N, 1))
    return pos, vel


def _waypoint_slope(entry, hdg_deg, dist_m, speed, delta_down, defaults,
                    dt, lead_s):
    """Fit the height change between two level portions of a waypoint leg."""
    duration = np.hypot(dist_m, delta_down) / speed
    level_s = lead_s + 2 * _SIGMA_T
    slope_s = duration - level_s
    if slope_s <= 0:
        raise ValueError("leg too short to level off")
    # Check the geometry in seconds, before rounding to whole samples.
    # The peak of a smoothed step in vertical speed is |v_d| / (sigma sqrt(2 pi)).
    # A preceding climb's own transition is independent of this leg.
    v_d = abs(delta_down) / slope_s
    max_v_d = 0.5 * _G0 * _SIGMA_T * sqrt(2 * pi)
    limit = "max_climb_angle_deg" if delta_down < 0 else "max_descent_angle_deg"
    height_limit = dist_m * np.tan(np.radians(defaults[limit]))
    if v_d > min(max_v_d, height_limit / duration):
        # Name the tighter limit: a leg that meets it meets the other too.
        if max_v_d <= height_limit / duration:
            raise ValueError("leg too short to level off within 0.5 g")
        raise ValueError("leg too short to reach altitude within the angle limit "
                         f"({limit} = {defaults[limit]:g} deg)")

    # Round to the nearest step unless rounding down would break a limit.
    steps = round(duration / dt)
    rounded = steps * dt
    if (rounded <= level_s or
            abs(delta_down) > (rounded - level_s) * min(height_limit / rounded, max_v_d)):
        steps += 1
    pos, vel = _straight(entry, hdg_deg, dist_m, dist_m / (steps * dt), dt)
    # A transition can fall inside an interval. Its mean velocity advances
    # the truth by exactly the part of the interval spent on the slope.
    t = np.arange(steps + 1) * dt
    down = delta_down * np.clip((t - lead_s) / (steps * dt - level_s), 0.0, 1.0)
    pos[:, 2] += down
    vel[:-1, 2] = np.diff(down) / dt
    return pos, vel


def _level_entry(pos, vel, dt, defaults, level_s):
    """Delay a pattern or approach slope on its own track, up to the angle limit."""
    down = vel[:-1, 2]
    if down.size == 0 or down[0] == 0:
        return
    # Preserve the horizontal track, speeds along it and the far endpoint.
    # A short approach may have room for only part of the usual level time.
    change = pos[-1, 2] - pos[0, 2]
    if change == 0:
        return
    limit = "max_climb_angle_deg" if change < 0 else "max_descent_angle_deg"
    run = np.hypot(vel[:-1, 0], vel[:-1, 1]) * dt
    run[down == 0] = 0.0
    distance = np.r_[0.0, np.cumsum(run)]
    spare = distance[-1] - abs(change) / np.tan(np.radians(defaults[limit]))
    if spare <= 0:
        return
    hold = min(spare, np.interp(level_s / dt, np.arange(len(pos)), distance))
    slope = change / (distance[-1] - hold)
    pos[:, 2] = pos[0, 2] + slope * np.maximum(distance - hold, 0.0)
    down[:] = np.diff(pos[:, 2]) / dt


def _straight(entry, hdg_deg, dist_m, speed, dt):
    """Generates a straight, level, constant-speed segment.

    Args:
        entry: Entry NED position, shape (3,) [m].
        hdg_deg: Heading [deg].
        dist_m: Distance to travel [m].
        speed: Speed [m/s].
        dt: Sample interval [s].

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (pos, vel), NED position
            and velocity arrays, each shape (N, 3).
    """
    hdg = np.deg2rad(hdg_deg)
    # --8<-- [start:whole_steps_straight]
    steps = round(dist_m / (speed * dt))
    if steps == 0:                      # less than half a step to go
        return np.array([entry], dtype=float), np.zeros((1, 3))
    speed = dist_m / (steps * dt)       # end on the fix, on a sample
    # --8<-- [end:whole_steps_straight]
    N   = steps + 1
    t_  = np.arange(N) * dt
    pos = np.zeros((N, 3))
    pos[:, 0] = entry[0] + speed * np.cos(hdg) * t_
    pos[:, 1] = entry[1] + speed * np.sin(hdg) * t_
    pos[:, 2] = entry[2]
    vel = np.tile([speed * np.cos(hdg), speed * np.sin(hdg), 0.0], (N, 1))
    return pos, vel


def _turn(entry, hdg_start_deg, hdg_end_deg, speed, alt_ned, R_turn, dt,
          delta_deg=None, min_steps=0):
    """Generates a coordinated, constant-altitude horizontal turn.

    Direction is chosen as the shortest arc from hdg_start_deg to
    hdg_end_deg, unless delta_deg gives the turn explicitly. The turn
    rate is adjusted slightly so that the turn ends on the target heading
    at a whole sample; a turn of less than half a step is no turn, unless
    min_steps is 1.

    Args:
        entry: Entry NED position, shape (3,) [m].
        hdg_start_deg: Initial heading [deg].
        hdg_end_deg: Target heading [deg].
        speed: Speed [m/s], assumed constant through the turn.
        alt_ned: Constant NED Down coordinate during the turn [m].
        R_turn: Turn radius [m].
        dt: Sample interval [s].
        delta_deg: Signed heading change [deg], positive to the right,
            which may exceed 180° in either direction. When given,
            hdg_end_deg is ignored. Defaults to None.
        min_steps: 1 to fly a turn of under half a step in one step, at a
            lower rate, rather than leave it out; a turn of under 1e-6°
            is still left out. Defaults to 0.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray, float]: (pos, vel,
            exit_hdg), NED position and velocity arrays (each shape
            (N, 3)), and the exiting heading [deg].
    """
    turn_rate = speed / R_turn
    hdg0  = np.deg2rad(hdg_start_deg)
    if delta_deg is None:
        delta = np.deg2rad(hdg_end_deg) - hdg0
        delta = (delta + np.pi) % (2 * np.pi) - np.pi   # wrap to (−π, π]
    else:
        delta = np.deg2rad(delta_deg)
    sign  = float(np.sign(delta)) if delta != 0.0 else 1.0
    steps = round(abs(delta) / turn_rate / dt)
    if abs(delta) > _TINY_TURN:
        steps = max(steps, min_steps)
    if steps == 0:                      # less than half a step of turning
        return (np.array([entry], dtype=float),
                np.array([[speed * np.cos(hdg0), speed * np.sin(hdg0), 0.0]]),
                float(np.rad2deg(hdg0)))
    turn_rate = abs(delta) / (steps * dt)   # end on the heading, on a sample
    N     = steps + 1
    t_    = np.arange(N) * dt
    hdg_t = hdg0 + sign * turn_rate * t_
    vR    = speed / (sign * turn_rate)
    pos   = np.zeros((N, 3))
    pos[:, 0] = entry[0] + vR * (np.sin(hdg_t) - np.sin(hdg0))
    pos[:, 1] = entry[1] + vR * (np.cos(hdg0)  - np.cos(hdg_t))
    pos[:, 2] = alt_ned
    vel   = np.zeros((N, 3))
    vel[:, 0] = speed * np.cos(hdg_t)
    vel[:, 1] = speed * np.sin(hdg_t)
    exit_hdg = float(np.rad2deg(hdg_t[-1]))
    return pos, vel, exit_hdg


def _orbit(entry, hdg_deg, speed, alt_ned, n_revs, R_turn, direction='right', dt=0.1):
    """Generates n complete horizontal circles at constant altitude.

    The turn rate is adjusted slightly so the last circle closes on a
    whole sample.

    Args:
        entry: Entry NED position, shape (3,) [m].
        hdg_deg: Initial heading [deg].
        speed: Speed [m/s], assumed constant through the orbit.
        alt_ned: Constant NED Down coordinate during the orbit [m].
        n_revs: Number of complete revolutions.
        R_turn: Turn radius [m].
        direction: Turn direction, 'right' or 'left'. Defaults to
            'right'.
        dt: Sample interval [s]. Defaults to 0.1.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (pos, vel), NED position
            and velocity arrays, each shape (N, 3).
    """
    turn_rate = speed / R_turn
    sign  = 1.0 if direction == 'right' else -1.0
    hdg0  = np.deg2rad(hdg_deg)
    dur   = n_revs * 2.0 * np.pi / turn_rate
    steps = max(1, round(dur / dt))
    turn_rate = n_revs * 2.0 * np.pi / (steps * dt)   # close the circle on a sample
    N     = steps + 1
    t_    = np.arange(N) * dt
    hdg_t = hdg0 + sign * turn_rate * t_
    vR    = speed / (sign * turn_rate)
    pos   = np.zeros((N, 3))
    pos[:, 0] = entry[0] + vR * (np.sin(hdg_t) - np.sin(hdg0))
    pos[:, 1] = entry[1] + vR * (np.cos(hdg0)  - np.cos(hdg_t))
    pos[:, 2] = alt_ned
    vel   = np.zeros((N, 3))
    vel[:, 0] = speed * np.cos(hdg_t)
    vel[:, 1] = speed * np.sin(hdg_t)
    return pos, vel


def _speeds_over(v_a, v_b, length, steps, dt):
    """Speeds at the samples of a segment that changes speed steadily over a length.

    The truth steps each sample's velocity forward (forward Euler), so the
    length is the sum of v dt over the first `steps` samples. A bump
    c k (steps - k) in speed, zero at both ends, makes that sum the
    length, so the segment ends on it, and on both speeds, exactly.

    Args:
        v_a: Speed at the start [m/s].
        v_b: Speed at the end [m/s].
        length: Length to fly [m].
        steps: Number of steps, 1 or more.
        dt: Sample interval [s].

    Returns:
        numpy.ndarray: The speeds, shape (steps + 1,) [m/s].
    """
    n = np.arange(steps + 1, dtype=float)   # an int sum of k (steps - k) can overflow
    ramp = v_a + (v_b - v_a) * n / steps
    bump = n * (steps - n)
    short = length / dt - ramp[:-1].sum()
    v = ramp + short / bump[:-1].sum() * bump if bump[:-1].sum() > 0 else ramp
    if steps == 1 or (v[:-1] <= 0.0).any():
        # One step, or a bump that would stop or reverse the aircraft: scale
        # the steps flown instead, still ending on v_b.
        v = np.append(ramp[:-1] * (length / (dt * ramp[:-1].sum())), v_b)
    return v


def _changing(entry, hdg_deg, speed_start, speed_end, alt_ned_end, R_turn, dt,
              delta_deg=None, dist_m=None, min_steps=0):
    """Generates a turn or a straight that changes speed and altitude steadily.

    The speed along the path changes steadily in time from speed_start to
    speed_end. The altitude changes in step with the distance flown, at a
    constant flight-path angle, from the entry's to alt_ned_end. To end on
    its length at a whole sample, the segment adds a gentle bump of speed,
    zero at both ends, so it starts and ends on its speeds exactly; the
    radius of a turn is kept.

    Args:
        entry: Entry NED position, shape (3,) [m].
        hdg_deg: Heading at the start [deg].
        speed_start: Speed along the path at the start [m/s].
        speed_end: Speed along the path at the end [m/s].
        alt_ned_end: NED Down coordinate at the end [m].
        R_turn: Turn radius [m].
        dt: Sample interval [s].
        delta_deg: For a turn, the signed heading change [deg], positive
            to the right. Defaults to None.
        dist_m: For a straight, its horizontal length [m]. Defaults to None.
        min_steps: 1 to fly a turn of under half a step in one step, on a
            circle wide enough to fly it at speed, as `_turn` does; R_turn
            is then not kept. Defaults to 0.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray, float]: (pos, vel, exit_hdg),
            NED position and velocity arrays (each shape (N, 3)), and the
            heading at the end [deg].
    """
    psi0 = np.radians(hdg_deg)
    if delta_deg is not None:
        sign = 1.0 if delta_deg >= 0.0 else -1.0
        length = abs(np.radians(delta_deg)) * R_turn
    else:
        length = float(dist_m)
    climb = alt_ned_end - entry[2]
    cos_gamma = length / np.hypot(length, climb) if length > 0.0 else 1.0
    v_h_mean = 0.5 * (speed_start + speed_end) * cos_gamma
    steps = round(length / (v_h_mean * dt)) if length > 0.0 else 0
    if (steps == 0 and min_steps and delta_deg is not None
            and abs(np.radians(delta_deg)) > _TINY_TURN):
        # A turn of under half a step flown in one: on a wider circle, so
        # the step is flown at speed, as `_turn` lowers its rate.
        steps = 1
        R_turn = v_h_mean * dt / abs(np.radians(delta_deg))
        length = abs(np.radians(delta_deg)) * R_turn
        cos_gamma = length / np.hypot(length, climb)
    if steps == 0:                      # less than half a step to go
        return (np.array([entry], dtype=float),
                np.array([[speed_start * np.cos(psi0), speed_start * np.sin(psi0), 0.0]]),
                float(hdg_deg))
    v_h = _speeds_over(speed_start * cos_gamma, speed_end * cos_gamma, length, steps, dt)
    s = np.concatenate([[0.0], np.cumsum(v_h[:-1] * dt)])
    t_ = np.arange(steps + 1) * dt
    if delta_deg is not None:
        psi = psi0 + sign * s / R_turn
        north = entry[0] + sign * R_turn * (np.sin(psi) - np.sin(psi0))
        east = entry[1] + sign * R_turn * (np.cos(psi0) - np.cos(psi))
    else:
        psi = np.full_like(t_, psi0)
        north = entry[0] + s * np.cos(psi0)
        east = entry[1] + s * np.sin(psi0)
    pos = np.column_stack([north, east, entry[2] + climb * s / length])
    vel = np.column_stack([v_h * np.cos(psi), v_h * np.sin(psi), climb / length * v_h])
    exit_hdg = float(np.degrees(psi[-1])) if delta_deg is not None else float(hdg_deg)
    return pos, vel, exit_hdg


def _dubins(start, hdg_start_deg, end, hdg_end_deg, R_turn):
    """Finds the shortest path of turns and a straight between two poses.

    This is a Dubins path: three segments, each a turn of radius R_turn
    or a straight, turn-straight-turn or turn-turn-turn. Any of them may
    be of zero length. The formulas are those of Shkel and Lumelsky
    (2001), in (North, East) axes: there a heading is the angle from the
    first axis toward the second, so their left turn, toward a larger
    angle, is a turn to the right.

    Args:
        start: Start (North, East) position [m].
        hdg_start_deg: Heading at the start [deg].
        end: End (North, East) position [m].
        hdg_end_deg: Heading at the end [deg].
        R_turn: Turn radius [m].

    Returns:
        list[tuple[str, float]]: Three segments in order, each
            ('turn', signed heading change [deg], positive to the right)
            or ('straight', length [m]).
    """
    two_pi = 2.0 * np.pi

    def mod(angle):
        angle %= two_pi
        return 0.0 if angle > two_pi - 1e-9 else angle   # no full circle for rounding

    d_N, d_E = end[0] - start[0], end[1] - start[1]
    d = np.hypot(d_N, d_E) / R_turn
    theta = mod(np.arctan2(d_E, d_N))
    a = mod(np.radians(hdg_start_deg) - theta)
    b = mod(np.radians(hdg_end_deg) - theta)
    sa, sb, ca, cb, cab = np.sin(a), np.sin(b), np.cos(a), np.cos(b), np.cos(a - b)
    tol = -1e-9                         # a tangent of length 0 may square to just below 0
    paths = []                          # (word, t, p, q): + is a right turn, S a straight
    p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sa - sb)
    if p2 >= tol:
        tmp = np.arctan2(cb - ca, d + sa - sb)
        paths.append(("+S+", mod(-a + tmp), np.sqrt(max(p2, 0.0)), mod(b - tmp)))
    p2 = 2.0 + d * d - 2.0 * cab + 2.0 * d * (sb - sa)
    if p2 >= tol:
        tmp = np.arctan2(ca - cb, d - sa + sb)
        paths.append(("-S-", mod(a - tmp), np.sqrt(max(p2, 0.0)), mod(-b + tmp)))
    p2 = -2.0 + d * d + 2.0 * cab + 2.0 * d * (sa + sb)
    if p2 >= tol:
        p = np.sqrt(max(p2, 0.0))
        tmp = np.arctan2(-ca - cb, d + sa + sb) - np.arctan2(-2.0, p)
        paths.append(("+S-", mod(-a + tmp), p, mod(-b + tmp)))
    p2 = d * d - 2.0 + 2.0 * cab - 2.0 * d * (sa + sb)
    if p2 >= tol:
        p = np.sqrt(max(p2, 0.0))
        tmp = np.arctan2(ca + cb, d - sa - sb) - np.arctan2(2.0, p)
        paths.append(("-S+", mod(a - tmp), p, mod(b - tmp)))
    tmp = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sa - sb)) / 8.0
    if abs(tmp) <= 1.0:
        p = mod(two_pi - np.arccos(tmp))
        t = mod(a - np.arctan2(ca - cb, d - sa + sb) + p / 2.0)
        paths.append(("-+-", t, p, mod(a - b - t + p)))
    tmp = (6.0 - d * d + 2.0 * cab + 2.0 * d * (sb - sa)) / 8.0
    if abs(tmp) <= 1.0:
        p = mod(two_pi - np.arccos(tmp))
        t = mod(-a - np.arctan2(ca - cb, d + sa - sb) + p / 2.0)
        paths.append(("+-+", t, p, mod(b - a - t + p)))
    word, *lengths = min(paths, key=lambda path: path[1] + path[2] + path[3])
    segments = []
    for kind, length in zip(word, lengths):
        if kind == "S":
            segments.append(("straight", float(length * R_turn)))
        else:
            segments.append(("turn", float(np.degrees(length)) * (1.0 if kind == "+" else -1.0)))
    return segments


class _Flight:
    """Flies a pattern's turns and straights one after another, as the truth will.

    It keeps the pose reached, the truth's geodetic position (stepped as
    `TruthTrajectory` steps it) and the horizontal length flown, which a
    `law` uses to change speed and altitude.

    Args:
        entry: NED position at the start, shape (3,) [m].
        geo: Where the truth is there, a `_NedPosition` or `_WanderPosition`.
        hdg_deg: Heading at the start [deg].
        speed: Speed [m/s], held when there is no law.
        R_turn: Turn radius [m].
        dt: Sample interval [s].
        law: None to hold the speed and altitude. Otherwise a function of
            (distance flown before a segment [m], its length [m], whether
            it is the last) giving (speed at its start, speed at its end
            [m/s], NED Down at its end [m]), which `_changing` flies.
    """

    def __init__(self, entry, geo, hdg_deg, speed, R_turn, dt, law=None):
        self.pos, self.hdg, self.geo = np.asarray(entry, dtype=float), float(hdg_deg), geo
        self.speed, self.R_turn, self.dt, self.law = speed, R_turn, dt, law
        self.flown = 0.0                # horizontal length of the segments so far [m]
        self.segments = []
        self.min_steps = 0              # 1: a turn of under half a step takes one

    def _fly(self, pos, vel, hdg):
        self.segments.append((pos, vel))
        self.pos = pos[-1]
        if len(pos) > 1:                # a segment of under half a step isn't flown
            self.hdg = hdg
        self.geo = self.geo.advance(vel, self.dt)

    def turn(self, delta_deg, last=False):
        """Turns by delta_deg [deg], positive to the right."""
        length = abs(np.radians(delta_deg)) * self.R_turn
        if self.law is None:
            pos, vel, exit_hdg = _turn(self.pos, self.hdg, None, self.speed, self.pos[2],
                                       self.R_turn, self.dt, delta_deg=delta_deg,
                                       min_steps=self.min_steps)
        else:
            v_a, v_b, D_b = self.law(self.flown, length, last)
            pos, vel, exit_hdg = _changing(self.pos, self.hdg, v_a, v_b, D_b, self.R_turn,
                                           self.dt, delta_deg=delta_deg,
                                           min_steps=self.min_steps)
        self.flown += length
        self._fly(pos, vel, exit_hdg)

    def straight(self, hdg_deg, dist_m, last=False):
        """Flies dist_m [m] on the heading hdg_deg [deg]."""
        if self.law is None:
            pos, vel = _straight(self.pos, hdg_deg, dist_m, self.speed, self.dt)
        else:
            v_a, v_b, D_b = self.law(self.flown, dist_m, last)
            pos, vel, _ = _changing(self.pos, hdg_deg, v_a, v_b, D_b, self.R_turn, self.dt,
                                    dist_m=dist_m)
        self.flown += dist_m
        self._fly(pos, vel, hdg_deg)

    def dubins(self, end_NE, hdg_end_deg):
        """Flies the shortest path of turns and a straight to a pose (`_dubins`)."""
        for kind, value in _dubins(self.pos[:2], self.hdg, end_NE, hdg_end_deg, self.R_turn):
            if kind == "turn":
                self.turn(value)
            else:
                self.straight(self.hdg, value)

    def trial(self):
        """A copy to fly ahead on, to see where segments end, leaving this one as it is."""
        other = copy.copy(self)
        other.segments = list(self.segments)
        return other

    def run_in(self, fix, course_deg):
        """Joins a course through a fix, unless already on it there.

        Being on it means within the frame's `on_course_deg`. What is left
        is then turned at the fix, and the smoothing rounds it off.

        The shortest path of turns and a straight (`_dubins`) to two turn
        radii short of the fix on the course, then a straight to the fix,
        flown on the rhumb line from where the truth is, as a waypoint leg
        is, so what follows starts on the fix.

        Args:
            fix: (lat_deg, lon_deg) of the fix [deg].
            course_deg: The course through the fix [deg].
        """
        off_deg = abs((course_deg - self.hdg + 180.0) % 360.0 - 180.0)
        if off_deg <= self.geo.on_course_deg:
            if off_deg > _NedPosition.on_course_deg:
                self.hdg = course_deg
            return
        course = np.radians(course_deg)
        self.dubins(self.pos[:2] - 2.0 * self.R_turn * np.array([np.cos(course), np.sin(course)]),
                    course_deg)
        bearing_deg, dist_h_m = self.geo.line_to(fix)
        self.straight(bearing_deg, dist_h_m)

    def joined(self):
        """The segments joined: NED (pos, vel), each shape (N, 3)."""
        return _join(self.segments)


def _racetrack(entry, geo, hdg_deg, speed, R_turn, fix, inbound_deg, leg_m, laps,
               turns="right", dt=0.1, law=None):
    """Flies laps of a racetrack whose inbound leg ends at a fix.

    A lap starts at the fix: a 180° turn, the outbound leg from abeam the
    fix, a 180° turn, and the inbound leg back to the fix. The inbound leg
    is flown on the rhumb line from where the turn ended, as a waypoint
    leg is, so every lap ends on the fix. When the aircraft reaches the
    fix on another course, the first lap's turn is the join: the shortest
    path of turns and a straight (`_dubins`) to abeam the fix on the
    outbound heading. On the inbound course, that is the 180° turn.

    Args:
        entry: NED position at the fix, where the pattern starts, shape (3,) [m].
        geo: Where the truth is there, a `_NedPosition` or `_WanderPosition`.
        hdg_deg: Heading on reaching the fix [deg].
        speed: Speed [m/s], held through the pattern when there is no law.
        R_turn: Turn radius [m].
        fix: (lat_deg, lon_deg) of the fix [deg].
        inbound_deg: Inbound course [deg].
        leg_m: Length of the outbound leg, from abeam the fix [m].
        laps: Number of laps, a whole number above 0.
        turns: Direction of the turns, 'right' or 'left'. Defaults to 'right'.
        dt: Sample interval [s]. Defaults to 0.1.
        law: As for `_Flight`. Defaults to None.

    Returns:
        tuple: (pos, vel, exit_hdg, length): the joined NED position and
            velocity arrays (each shape (N, 3)), the heading at the fix
            after the last lap [deg], and the horizontal length of the
            turns and straights [m].
    """
    sign = 1.0 if turns == "right" else -1.0
    course = np.radians(inbound_deg)
    along = np.array([np.cos(course), np.sin(course)])        # the inbound course
    side = sign * np.array([-np.sin(course), np.cos(course)])  # toward the outbound leg
    fix_NE = np.asarray(entry, dtype=float)[:2]
    f = _Flight(entry, geo, hdg_deg, speed, R_turn, dt, law)

    def half_circle_to(hdg_deg):
        # About 180° the way of the turns, ending on hdg_deg exactly, so a
        # heading that is a little off doesn't carry on to the next leg.
        f.turn(sign * 180.0 + (hdg_deg - f.hdg - sign * 180.0 + 180.0) % 360.0 - 180.0)

    # --8<-- [start:racetrack_lap]
    for lap in range(laps):
        # Where the lap starts is the fix in the flat frame: the last lap
        # ended on it on the ellipsoid, a little away from fix_NE.
        lap_fix = f.pos[:2].copy()
        if lap == 0:
            f.dubins(fix_NE + 2.0 * R_turn * side, inbound_deg + 180.0)
        else:
            half_circle_to(inbound_deg + 180.0)
        # The outbound leg ends leg_m past abeam the fix.
        f.straight(f.hdg, max(0.0, float(np.dot(f.pos[:2] - lap_fix, along)) + leg_m))
        half_circle_to(inbound_deg)
        bearing_deg, dist_h_m = f.geo.line_to(fix)
        f.straight(bearing_deg, dist_h_m, last=lap == laps - 1)
    # --8<-- [end:racetrack_lap]
    return (*f.joined(), f.hdg, f.flown)


def _figure_eight(entry, geo, hdg_deg, speed, R_turn, fix, axis_deg, loops,
                  first_turn="right", dt=0.1, law=None):
    """Flies loops of a figure-eight: two circles that touch at a fix.

    Both circles have radius R_turn and touch at the fix, where their
    common tangent is the axis, one on each side of it. A loop goes
    through the fix on the axis heading, around a full circle the
    first_turn way, back through the fix, and around the other circle the
    other way. Full circles close on themselves, as the truth steps them.
    When the aircraft reaches the fix on another course, a join comes
    first: the shortest path of turns and a straight (`_dubins`) to two
    turn radii short of the fix on the axis, then a straight to the fix,
    flown on the rhumb line from where the truth is, as a waypoint leg is,
    so the loops start on the fix.

    Args:
        entry: NED position at the fix, where the pattern starts, shape (3,) [m].
        geo: Where the truth is there, a `_NedPosition` or `_WanderPosition`.
        hdg_deg: Heading on reaching the fix [deg].
        speed: Speed [m/s], held through the pattern when there is no law.
        R_turn: Turn radius [m].
        fix: (lat_deg, lon_deg) of the fix [deg].
        axis_deg: Heading through the fix [deg].
        loops: Number of loops, a whole number above 0.
        first_turn: Direction of the first circle, 'right' or 'left'.
            Defaults to 'right'.
        dt: Sample interval [s]. Defaults to 0.1.
        law: As for `_Flight`. Defaults to None.

    Returns:
        tuple: (pos, vel, exit_hdg, length): the joined NED position and
            velocity arrays (each shape (N, 3)), the heading at the fix
            after the last loop [deg], and the horizontal length of the
            turns and straights [m].
    """
    sign = 1.0 if first_turn == "right" else -1.0
    f = _Flight(entry, geo, hdg_deg, speed, R_turn, dt, law)
    # --8<-- [start:figure_eight]
    f.run_in(fix, axis_deg)
    for loop in range(loops):
        f.turn(sign * 360.0)
        f.turn(-sign * 360.0, last=loop == loops - 1)
    # --8<-- [end:figure_eight]
    return (*f.joined(), f.hdg, f.flown)


def _raster(entry, geo, hdg_deg, speed, R_turn, fix, track_deg, line_m, spacing_m, lines,
            first_turn="right", dt=0.1, law=None, speed_max=None):
    """Flies a raster survey: parallel lines, spacing_m apart, the first from a fix.

    The first line starts at the fix on the track; each line after it is
    flown the other way, spacing_m to the first_turn side of the last, so
    the turns at the line ends alternate. A turn onto a line is two
    halves with a straight across between them, flown on the heading
    square to the track. A half is a turn away from the next line by
    alpha and a turn toward it by 90° + alpha, on circles that touch, so
    with the straight across of length d the lines are
    2R (2 cos(alpha) - 1) + d apart. When the spacing is at least two turn
    radii (and a margin of two steps' flight), alpha is 0: a U-turn of two
    quarter circles and a straight. When it is tighter, it is a bulb
    turn, with alpha set for a straight across of that margin. An alpha
    too small to fly, under half a step, is 0 too: a turn that short is
    not flown, and the turns after it would leave the line off its
    heading; the U-turn's straight across is then nearly the margin.

    The turns end on whole steps, which changes their radii a little, so
    the straight across is measured from where the truth is: across the
    track from the fix, less what the second half will add, flown ahead on
    a copy. Each line is flown on the track's heading or its reverse, so
    the lines stay parallel, and its length is measured the same way,
    along the track from the fix, so every line starts and ends abeam the
    first. When the aircraft reaches the fix on another course, a join
    comes first, as for the figure-eight (`_Flight.run_in`).

    Args:
        entry: NED position at the fix, where the pattern starts, shape (3,) [m].
        geo: Where the truth is there, a `_NedPosition` or `_WanderPosition`.
        hdg_deg: Heading on reaching the fix [deg].
        speed: Speed [m/s], held through the pattern when there is no law.
        R_turn: Turn radius [m].
        fix: (lat_deg, lon_deg) of the fix [deg].
        track_deg: Heading of the first line [deg].
        line_m: Length of a line [m].
        spacing_m: Distance between neighbouring lines [m].
        lines: Number of lines, a whole number above 0.
        first_turn: Direction of the first turn, and the side of the
            second line, 'right' or 'left'. Defaults to 'right'.
        dt: Sample interval [s]. Defaults to 0.1.
        law: As for `_Flight`. Defaults to None.
        speed_max: The fastest the pattern is flown [m/s], with a law
            that speeds up; it sets the margin and the shortest turn.
            Defaults to None, for speed.

    Returns:
        tuple: (pos, vel, exit_hdg, length): the joined NED position and
            velocity arrays (each shape (N, 3)), the heading at the end of
            the last line [deg], and the horizontal length of the turns and
            straights [m].
    """
    sign = 1.0 if first_turn == "right" else -1.0
    f = _Flight(entry, geo, hdg_deg, speed, R_turn, dt, law)
    step_m = max(speed, speed_max or speed) * dt
    margin_m = 2.0 * step_m
    alpha_deg = 0.0
    if spacing_m < 2.0 * R_turn + margin_m:
        # Clipped: with a coarse step and a tight turn the margin can make
        # it a full loop, alpha 180°, and the straight across is longer.
        cos_alpha = np.clip((spacing_m - margin_m + 2.0 * R_turn) / (4.0 * R_turn), -1.0, 1.0)
        alpha_rad = float(np.arccos(cos_alpha))
        if alpha_rad * R_turn >= 0.5 * step_m:
            alpha_deg = float(np.degrees(alpha_rad))

    def from_fix(flight):
        # How far the truth is from the fix along the track, and across it
        # to the first_turn side [m].
        bearing_deg, dist_h_m = flight.geo.line_from(fix)
        off = np.radians(bearing_deg - track_deg)
        return dist_h_m * np.cos(off), sign * dist_h_m * np.sin(off)

    def first_half(flight, way):
        # Away from the next line by alpha, toward it by 90° + alpha.
        if alpha_deg:
            flight.turn(-way * alpha_deg)
        flight.turn(way * (90.0 + alpha_deg))

    def second_half(flight, way):
        # Toward the line by 90° + alpha, onto it, and away by alpha.
        flight.turn(way * (90.0 + alpha_deg))
        if alpha_deg:
            flight.turn(-way * alpha_deg)

    # --8<-- [start:raster]
    f.run_in(fix, track_deg)
    for line in range(lines):
        if line > 0:                    # the turn onto this line, the way it alternates
            way = sign if line % 2 else -sign
            first_half(f, way)
            ahead = f.trial()           # where the second half takes the truth
            second_half(ahead, way)
            across = from_fix(f)[1]
            added = from_fix(ahead)[1] - across
            f.straight(f.hdg, max(0.0, line * spacing_m - across - added))
            second_half(f, way)
        # Even lines are flown along the track to line_m from the fix, odd
        # ones back to abeam it.
        along = from_fix(f)[0]
        dist_m = line_m - along if line % 2 == 0 else along
        f.straight(track_deg + 180.0 * (line % 2), max(0.0, dist_m), last=line == lines - 1)
    # --8<-- [end:raster]
    return (*f.joined(), f.hdg, f.flown)


def _pattern_radius(pattern, speed, speed_exit, bank_deg_default):
    """The turn radius of a pattern [m]: at its bank angle, for the faster of its two speeds."""
    bank_rad = np.radians(float(pattern.get("bank_angle_deg", bank_deg_default)))
    return max(speed, speed_exit) ** 2 / (_G0 * np.tan(bank_rad))


def _exit_law(speed, speed_exit, alt_ned, alt_ned_exit, length_m=None):
    """The speed and altitude of a pattern's change, as `_racetrack`'s `law`.

    Spread over the pattern (length_m given, its length [m]), both change
    steadily with the distance flown; on its last leg (length_m None),
    only on the last segment. Either way the last segment ends on the exit
    values exactly.
    """
    def at(s_m):
        f = 0.0 if length_m is None else min(s_m / length_m, 1.0)
        return speed + (speed_exit - speed) * f, alt_ned + (alt_ned_exit - alt_ned) * f

    def law(flown_m, segment_m, last):
        v_a = at(flown_m)[0]
        v_b, D_b = (speed_exit, alt_ned_exit) if last else at(flown_m + segment_m)
        return v_a, v_b, D_b
    return law


def _fly_pattern(pattern, entry, geo, hdg_deg, speed, alt_ned, alt_m, fix, bank_deg_default,
                 alt0_msl, dt):
    """Flies a waypoint's pattern from its fix, with its exit change if it has one.

    Args:
        pattern: The waypoint's checked `pattern` mapping.
        entry: NED position at the fix, shape (3,) [m].
        geo: Where the truth is there, a `_NedPosition` or `_WanderPosition`.
        hdg_deg: Heading on reaching the fix [deg].
        speed: Speed on reaching the fix [m/s].
        alt_ned: NED Down coordinate at the fix [m].
        alt_m: Altitude at the fix, above mean sea level [m].
        fix: (lat_deg, lon_deg) of the fix [deg].
        bank_deg_default: `defaults.bank_angle_deg` [deg].
        alt0_msl: Altitude of the NED origin, above mean sea level [m].
        dt: Sample interval [s].

    Returns:
        tuple: (pos, vel, exit_hdg, speed_exit, alt_exit_m): the NED
            position and velocity arrays, the heading [deg], speed [m/s]
            and altitude above mean sea level [m] at the end.
    """
    exit_ = pattern.get("exit") or {}
    speed_exit = float(exit_["speed_kt"]) * _KT if "speed_kt" in exit_ else speed
    alt_exit_m = float(exit_["alt_ft"]) * _FT if "alt_ft" in exit_ else alt_m
    # Without an exit altitude, hold the one the leg ended at: it may be up
    # to 1 m from the waypoint's, which isn't a change to fly.
    alt_ned_exit = -(alt_exit_m - alt0_msl) if "alt_ft" in exit_ else alt_ned
    changes = speed_exit != speed or alt_ned_exit != alt_ned
    last_leg = exit_.get("change", "spread") == "last_leg"
    R_turn = _pattern_radius(pattern, speed, speed_exit, bank_deg_default)

    def course(key):
        """The pattern's own course, true at the fix, or the heading flown in."""
        return geo.course_at(fix, float(pattern[key])) if key in pattern else float(hdg_deg)

    if pattern["type"] == "orbit":
        turns = int(pattern["turns"])
        sign = 1.0 if pattern.get("direction", "right") == "right" else -1.0
        if not changes:
            pos, vel = _orbit(entry, hdg_deg, speed, alt_ned, turns, R_turn,
                              direction=pattern.get("direction", "right"), dt=dt)
            return pos, vel, hdg_deg, speed, alt_m
        # The change over every circle, or over the last.
        held = turns - 1 if last_leg else 0
        segments = []
        if held:
            segments.append(_orbit(entry, hdg_deg, speed, alt_ned, held, R_turn,
                                   direction=pattern.get("direction", "right"), dt=dt))
            entry = segments[-1][0][-1]
        pos, vel, _ = _changing(entry, hdg_deg, speed, speed_exit, alt_ned_exit, R_turn, dt,
                                delta_deg=sign * 360.0 * (turns - held))
        segments.append((pos, vel))
        pos, vel = _join(segments)
        return pos, vel, hdg_deg, speed_exit, alt_exit_m

    # Racetrack, figure-eight and raster: laid out once at the entry speed to
    # measure them, then flown again with the change spread over them; a
    # change on the last leg needs no length, so it is flown once.
    if pattern["type"] == "racetrack":
        if "leg_length_nm" in pattern:
            leg_m = float(pattern["leg_length_nm"]) * _NM
        else:
            leg_m = float(pattern.get("leg_time_min", 1.0)) * 60.0 * speed
        def fly(law):
            return _racetrack(entry, geo, hdg_deg, speed, R_turn, fix,
                              course("inbound_course_deg"), leg_m,
                              int(pattern["laps"]), pattern.get("turns", "right"), dt, law)
    elif pattern["type"] == "raster":
        def fly(law):
            return _raster(entry, geo, hdg_deg, speed, R_turn, fix,
                           course("track_deg"),
                           float(pattern["line_length_nm"]) * _NM, float(pattern["line_spacing_m"]),
                           int(pattern["lines"]), pattern.get("first_turn", "right"), dt, law,
                           speed_max=max(speed, speed_exit))
    else:                               # figure_eight
        def fly(law):
            return _figure_eight(entry, geo, hdg_deg, speed, R_turn, fix,
                                 course("axis_deg"), int(pattern["loops"]),
                                 pattern.get("first_turn", "right"), dt, law)
    if changes and last_leg:
        pos, vel, exit_hdg, _ = fly(_exit_law(speed, speed_exit, alt_ned, alt_ned_exit))
    else:
        pos, vel, exit_hdg, length = fly(None)
        if changes:
            pos, vel, exit_hdg, _ = fly(_exit_law(speed, speed_exit, alt_ned, alt_ned_exit,
                                                  length))
    return pos, vel, exit_hdg, speed_exit, alt_exit_m


def _dubins_length(start, hdg_start_deg, end, hdg_end_deg, R_turn):
    """The length of the shortest path of turns and a straight between two poses [m]."""
    return sum(abs(np.radians(value)) * R_turn if kind == "turn" else value
               for kind, value in _dubins(start, hdg_start_deg, end, hdg_end_deg, R_turn))


def _approach(entry, geo, hdg_deg, speed, alt_ned, site, approach, bank_deg,
              max_climb_deg, max_descent_deg, alt0_msl, dt, glide_end_m=0.0):
    """Flies a landing's approach, from where the aircraft is to its glide path's end.

    The extended centreline is the rhumb line through the threshold on
    the runway heading, the line the truth flies at that heading. The
    aircraft joins it by the shortest path of turns and a straight
    (`_dubins`) at least two turn radii out from the final approach fix
    (FAF), `final_length_nm` from the threshold, and flies it to the FAF
    (already on it, two steps or more before the FAF, it flies straight on);
    the speed and altitude change steadily over the way there, to reach
    the approach speed and the glide path's altitude at the FAF. If that
    climb or descent is steeper than the `defaults` limits, the join is
    moved out along the centreline until it fits. From the FAF it
    descends at the glide path angle, at the approach speed, crossing the
    threshold at `threshold_crossing_height_ft`, to glide_end_m past it,
    where the flare starts.

    The join is aimed in the flat frame of the phases, then moved across
    by where the truth ends up from it, so the truth reaches the
    centreline on it, not beside it. The legs to the FAF and to the
    threshold are flown on the rhumb line from where the truth is, as a
    waypoint leg is.

    Args:
        entry: NED position at the start, shape (3,) [m].
        geo: Where the truth is there, a `_NedPosition` or `_WanderPosition`.
        hdg_deg: Heading at the start [deg].
        speed: Speed at the start [m/s].
        alt_ned: NED Down coordinate at the start [m].
        site: The landing's `site`: lat_deg, lon_deg, elevation_ft (of
            the threshold, above mean sea level) and heading_deg (true).
        approach: The landing's `approach`, every key filled in.
        bank_deg: Bank angle of the turns [deg].
        max_climb_deg: Steepest climb to the FAF [deg].
        max_descent_deg: Steepest descent to the FAF [deg].
        alt0_msl: Altitude of the NED origin, above mean sea level [m].
        dt: Sample interval [s].
        glide_end_m: Where the glide path ends, past the threshold along
            the runway [m]. Defaults to 0.0, the threshold.

    Returns:
        tuple: (pos, vel, R_turn, faf): the NED position and velocity arrays,
            each shape (N, 3), the turn radius [m] and the index of the FAF.
    """
    # --8<-- [start:approach]
    threshold = (float(site["lat_deg"]), float(site["lon_deg"]))
    runway_deg = geo.course_at(threshold, float(site["heading_deg"]))
    final_m = float(approach["final_length_nm"]) * _NM
    tan_gamma = np.tan(np.radians(float(approach["glide_path_deg"])))
    speed_app = float(approach["speed_kt"]) * _KT
    h_threshold = (float(site["elevation_ft"])
                   + float(approach["threshold_crossing_height_ft"])) * _FT
    h_faf = h_threshold + final_m * tan_gamma
    D_faf = -(h_faf - alt0_msl)
    R_turn = max(speed, speed_app) ** 2 / (_G0 * np.tan(np.radians(bank_deg)))

    # The centreline in the flat frame, from the threshold outward.
    out_deg = runway_deg + 180.0
    out = np.radians(out_deg)
    u_out = np.array([np.cos(out), np.sin(out)])
    u_right = np.array([-np.sin(out), np.cos(out)])      # right of the outward way

    def along_and_across(geo_):
        """Distance out along the centreline from the threshold, and to its right [m]."""
        bearing, dist = geo_.line_from(threshold)
        off = np.radians(bearing) - out
        return dist * np.cos(off), dist * np.sin(off)

    along, across = along_and_across(geo)
    threshold_NE = entry[:2] - along * u_out - across * u_right

    # How far out the join is, beyond the FAF: two turn radii, or none when
    # already on the centreline at least two steps before the FAF, then as far as the climb or
    # descent to the FAF needs. The path's length only grows with it.
    step_m = max(speed, speed_app) * dt
    on_it = (abs(across) < 10.0 and along > final_m + 2.0 * step_m
             and abs((hdg_deg - runway_deg + 180.0) % 360.0 - 180.0) < 0.1)
    lead_min = 0.0 if on_it else 2.0 * R_turn
    climb = alt_ned - D_faf
    limit = max_climb_deg if climb > 0.0 else max_descent_deg
    need = abs(climb) / np.tan(np.radians(limit))

    def path(lead):
        join = threshold_NE + (final_m + lead) * u_out
        return _dubins_length(entry[:2], hdg_deg, join, runway_deg, R_turn) + lead

    lead = lead_min
    if path(lead) < need:
        lo, lead = lead_min, lead_min + need            # path(lead) >= lead >= need
        for _ in range(60):
            mid = 0.5 * (lo + lead)
            lo, lead = (lo, mid) if path(mid) >= need else (mid, lead)
        # The length can jump there, where the join passes behind the
        # aircraft and the path gains a loop: a radius on, the join moved
        # across below can't fall back short of it.
        lead += R_turn

    # A turn of under half a step is flown in one, gently, rather than left
    # out: a small turn onto the centreline matters at its far end.
    join = threshold_NE + (final_m + lead) * u_out
    best = None
    if on_it and lead == 0.0:
        # Already on it, with room: straight on to the FAF, without a join.
        best = 0.0, _Flight(entry, geo, hdg_deg, speed, R_turn, dt,
                            _exit_law(speed, speed_app, alt_ned, D_faf, along - final_m))
    for _ in range(0 if best is not None else 10):
        length = _dubins_length(entry[:2], hdg_deg, join, runway_deg, R_turn) + lead
        trial = _Flight(entry, geo, hdg_deg, speed, R_turn, dt,
                        _exit_law(speed, speed_app, alt_ned, D_faf, max(length, 1e-9)))
        trial.min_steps = 1
        trial.dubins(join, runway_deg)
        _, across = along_and_across(trial.geo)
        if best is None or abs(across) < best[0]:
            best = abs(across), trial
        if abs(across) < 1e-3:
            break
        join = join - across * u_right
    flight = best[1]

    # Along the centreline to the FAF, on the approach speed and the glide
    # path's altitude there, then down the glide path, over the threshold,
    # to its end.
    bearing, dist = flight.geo.line_to(threshold, 0.5 * (flight.geo.h_b + h_faf))
    flight.straight(bearing, max(dist - final_m, 0.0), last=True)
    faf = sum(len(p) - 1 for p, _ in flight.segments)
    h_end = h_threshold - glide_end_m * tan_gamma
    flight.law = lambda flown_m, segment_m, last: (speed_app, speed_app, -(h_end - alt0_msl))
    end = geo.along_runway(site, glide_end_m, h_end)
    bearing, dist = flight.geo.line_to(end, 0.5 * (h_faf + h_end))
    flight.straight(bearing, dist)
    # --8<-- [end:approach]
    pos, vel = flight.joined()
    return pos, vel, R_turn, faf


def _along_runway(site, distance_m, h_m):
    """(lat_deg, lon_deg) of the point distance_m past a site's threshold on its heading.

    The truth flies a constant heading on the rhumb line; over a runway's
    length, stepping out through the local radii gives the same point.
    """
    lat = np.radians(float(site["lat_deg"]))
    runway = np.radians(float(site["heading_deg"]))
    R_N, R_E = _radii(lat)
    return (float(site["lat_deg"]) + np.degrees(distance_m * np.cos(runway) / (R_N + h_m)),
            float(site["lon_deg"]) + np.degrees(distance_m * np.sin(runway)
                                                / ((R_E + h_m) * np.cos(lat))))


def _flare_plan(approach, touchdown, dt):
    """The flare a landing flies at a sample interval: `flare_shape`, on whole steps.

    The speed falls steadily, step by step, from the approach speed to the
    touchdown speed, over the whole number of steps nearest the flare's
    length, so the flare is the length those steps fly. It still leaves
    the glide path and touches down `distance_m` past the threshold: it
    starts where that length before the touchdown is, and its slope at
    touchdown is the one that drops it from the glide path there to the
    runway, a sink near `TOUCHDOWN_SINK_FPS`. When so coarse a step would
    start it before the threshold or end it rising, it flies its own
    length on those steps instead, with the speeds trimmed to it
    (`_speeds_over`).

    Args:
        approach: The landing's `approach`, every key filled in.
        touchdown: Its `touchdown`, every key filled in.
        dt: Sample interval [s].

    Returns:
        dict: `start_m` (where it starts, past the threshold), `length_m`,
        `height_m` (above the runway at its start), `slope` and
        `slope_end` (tan of the path angle at its ends), and `v_h`, the
        horizontal speed at each of its samples [m/s].
    """
    shape = flare_shape(approach, touchdown)
    slope = np.tan(np.radians(float(approach["glide_path_deg"])))
    v_a = float(approach["speed_kt"]) * _KT / np.hypot(1.0, slope)
    v_b = float(touchdown["speed_kt"]) * _KT / np.hypot(1.0, shape["slope_end"])
    distance_m = float(touchdown["distance_m"])
    float_m = distance_m - shape["meets_m"]
    # The truth steps each speed forward, so n steps of a steady ramp fly
    # (n (v_a + v_b) / 2 + (v_a - v_b) / 2) dt.
    steps = max(round((shape["length_m"] / dt - 0.5 * (v_a - v_b)) / (0.5 * (v_a + v_b))), 1)
    v_h = v_a + (v_b - v_a) * np.arange(steps + 1) / steps
    length_m = float(v_h[:-1].sum() * dt)
    if not 2.0 * float_m < length_m <= distance_m:
        # So coarse a step would start the flare before the threshold, or
        # end it rising: fly its own length on these steps instead, the
        # speeds trimmed to it, as `_changing` does.
        length_m = shape["length_m"]
        v_h = _speeds_over(v_a, v_b, length_m, steps, dt)
    height_m = slope * (length_m - float_m)     # the glide path's height where it starts
    return {"start_m": distance_m - length_m, "length_m": length_m,
            "height_m": height_m, "slope": slope,
            "slope_end": 2.0 * height_m / length_m - slope, "v_h": v_h}


def _flare(entry, geo, site, touchdown, plan, alt0_msl, dt):
    """Flies a landing's flare, from the end of its glide path to touching down.

    The slope of the height changes steadily with the distance flown, from
    the glide path's to the plan's `slope_end`, so the flare drops its
    length times the mean of the two, while the speed falls step by step
    as `_flare_plan` sets it. It touches down `distance_m` past the
    threshold, at the site elevation, flown on the rhumb line from where
    the truth is to there.

    Args:
        entry: NED position where the flare starts, shape (3,) [m].
        geo: Where the truth is there, a `_NedPosition` or `_WanderPosition`.
        site: The landing's `site`, as for `_approach`.
        touchdown: Its `touchdown`, every key filled in.
        plan: `_flare_plan` for the landing.
        alt0_msl: Altitude of the NED origin, above mean sea level [m].
        dt: Sample interval [s].

    Returns:
        tuple: (pos, vel): the NED position and velocity arrays, each
            shape (N, 3).
    """
    # --8<-- [start:flare]
    h_td = float(site["elevation_ft"]) * _FT
    aim = geo.along_runway(site, float(touchdown["distance_m"]), h_td)
    bearing, _ = geo.line_to(aim, 0.5 * (geo.h_b + h_td))
    psi = np.radians(bearing)
    v_h, slope, slope_end = plan["v_h"], plan["slope"], plan["slope_end"]
    s = np.concatenate([[0.0], np.cumsum(v_h[:-1] * dt)])     # distance flown [m]
    D_start = -(h_td + plan["height_m"] - alt0_msl)
    down = D_start + slope * s - (slope - slope_end) * s * s / (2.0 * plan["length_m"])
    # The truth steps each sample's velocity forward, so each Down
    # velocity is the step to the next sample's height.
    v_d = np.append(np.diff(down) / dt, slope_end * v_h[-1])
    pos = np.column_stack([entry[0] + s * np.cos(psi), entry[1] + s * np.sin(psi), down])
    vel = np.column_stack([v_h * np.cos(psi), v_h * np.sin(psi), v_d])
    # --8<-- [end:flare]
    return pos, vel


def _pitch_transition(entry, hdg_deg, speed, pitch_start_deg, pitch_end_deg,
                      v_end=None, dur=20.0, dt=0.1):
    """Smoothly ramps pitch angle, and optionally speed, over `dur` seconds at constant heading.

    Args:
        entry: Entry NED position, shape (3,) [m].
        hdg_deg: Heading [deg], held constant.
        speed: Initial speed [m/s].
        pitch_start_deg: Initial pitch angle [deg].
        pitch_end_deg: Final pitch angle [deg].
        v_end: Final speed [m/s]. Defaults to `speed` (no speed
            change) when None.
        dur: Duration of the ramp [s]. Defaults to 20.0.
        dt: Sample interval [s]. Defaults to 0.1.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (pos, vel), NED position
            and velocity arrays, each shape (N, 3).
    """
    if v_end is None:
        v_end = speed
    N    = max(2, int(dur / dt) + 1)
    t_   = np.arange(N) * dt
    alpha = t_ / t_[-1]
    pitch = np.deg2rad(pitch_start_deg + (pitch_end_deg - pitch_start_deg) * alpha)
    spd   = speed + (v_end - speed) * alpha
    hdg   = np.deg2rad(hdg_deg)
    v_h   = spd * np.cos(pitch)
    v_d   = -spd * np.sin(pitch)
    pos   = np.zeros((N, 3))
    pos[0] = entry
    for k in range(N - 1):
        pos[k+1, 0] = pos[k, 0] + v_h[k] * np.cos(hdg) * dt
        pos[k+1, 1] = pos[k, 1] + v_h[k] * np.sin(hdg) * dt
        pos[k+1, 2] = pos[k, 2] + v_d[k] * dt
    vel          = np.zeros((N, 3))
    vel[:, 0]    = v_h * np.cos(hdg)
    vel[:, 1]    = v_h * np.sin(hdg)
    vel[:, 2]    = v_d
    return pos, vel


def _takeoff(entry, hdg_deg, speed, pitch_deg, speed_end, duration_s, dt=0.1):
    """Generates the rotation/takeoff phase: pitch and speed ramp at fixed heading.

    Args:
        entry: Entry NED position, shape (3,) [m].
        hdg_deg: Heading [deg], held constant.
        speed: Initial speed [m/s].
        pitch_deg: Final pitch angle [deg], ramped from 0.
        speed_end: Final speed [m/s].
        duration_s: Duration of the rotation [s].
        dt: Sample interval [s]. Defaults to 0.1.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (pos, vel), NED position
            and velocity arrays, each shape (N, 3).
    """
    return _pitch_transition(
        entry, hdg_deg, speed,
        pitch_start_deg=0.0, pitch_end_deg=pitch_deg,
        v_end=speed_end, dur=duration_s, dt=dt)


def _speed_ramp(entry, hdg_deg, v_start, v_end, alt_ned, dur=20.0, dt=0.1):
    """Generates a linear speed change at constant heading and altitude.

    Args:
        entry: Entry NED position (first two components used), shape
            (3,) [m].
        hdg_deg: Heading [deg], held constant.
        v_start: Initial speed [m/s].
        v_end: Final speed [m/s].
        alt_ned: Constant NED Down coordinate [m].
        dur: Duration of the ramp [s]. Defaults to 20.0.
        dt: Sample interval [s]. Defaults to 0.1.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (pos, vel), NED position
            and velocity arrays, each shape (N, 3).
    """
    N    = max(2, int(dur / dt) + 1)
    t_   = np.arange(N) * dt
    spd  = v_start + (v_end - v_start) * t_ / t_[-1]
    hdg  = np.deg2rad(hdg_deg)
    pos  = np.zeros((N, 3))
    pos[0] = [entry[0], entry[1], alt_ned]
    for k in range(N - 1):
        pos[k+1, 0] = pos[k, 0] + spd[k] * np.cos(hdg) * dt
        pos[k+1, 1] = pos[k, 1] + spd[k] * np.sin(hdg) * dt
        pos[k+1, 2] = alt_ned
    vel       = np.zeros((N, 3))
    vel[:, 0] = spd * np.cos(hdg)
    vel[:, 1] = spd * np.sin(hdg)
    return pos, vel


def _meridian_arc(L_b):
    """Distance along the WGS84 meridian from the equator to latitude L_b.

    Helmert's series in the third flattening n, accurate to well under a
    millimetre.

    Args:
        L_b: Geodetic latitude [rad]; a float or an array.

    Returns:
        float | numpy.ndarray: Meridian arc length [m], negative south of
            the equator.
    """
    n = WGS84_F / (2.0 - WGS84_F)
    n2 = n * n
    return WGS84_A / (1.0 + n) * (
        (1.0 + n2 / 4.0 + n2 * n2 / 64.0) * L_b
        - 1.5 * (n - n2 * n / 8.0) * np.sin(2.0 * L_b)
        + 15.0 / 16.0 * (n2 - n2 * n2 / 4.0) * np.sin(4.0 * L_b)
        - 35.0 / 48.0 * n2 * n * np.sin(6.0 * L_b)
        + 315.0 / 512.0 * n2 * n2 * np.sin(8.0 * L_b))


def _isometric_latitude(L_b):
    """Isometric latitude of the WGS84 ellipsoid, q(L_b) [rad].

    On a line of constant heading psi, the longitude changes as
    d(lambda) = tan(psi)·dq.
    """
    e = sqrt(WGS84_E2)
    sL = np.sin(L_b)
    return np.arctanh(sL) - e * np.arctanh(e * sL)


def _rhumb_line(lat1_deg, lon1_deg, lat2_deg, lon2_deg, h_b=0.0):
    """Heading and distance of the WGS84 rhumb line from one point to another.

    A rhumb line keeps a constant heading. It is the path the truth flies
    on a straight or climbing leg, because `TruthTrajectory` integrates a
    constant-heading NED velocity through the local radii of curvature.
    The distance is measured at height h_b above the ellipsoid, as the
    truth's integration does: on a leg that changes height, pass the mean.

    Args:
        lat1_deg: Latitude of the start [deg].
        lon1_deg: Longitude of the start [deg].
        lat2_deg: Latitude of the end [deg].
        lon2_deg: Longitude of the end [deg].
        h_b: Geodetic height the leg is flown at [m]. Defaults to 0.0.

    Returns:
        tuple[float, float]: (heading_deg, distance_m), the constant true
            heading in [0, 360) and the horizontal distance along the line.
            The line takes the shorter way around in longitude.
    """
    # --8<-- [start:rhumb_line]
    L1, L2 = np.radians(lat1_deg), np.radians(lat2_deg)
    d_lambda = np.radians(lon2_deg - lon1_deg)
    d_lambda = (d_lambda + np.pi) % (2.0 * np.pi) - np.pi
    d_L = L2 - L1
    # At height h_b, d(lambda) = tan(psi)·(R_N + h)/((R_E + h)·cos L)·dL:
    # the isometric latitude scaled by (1 + h/R_N)/(1 + h/R_E), taken at
    # the mid-latitude since it barely changes along a leg.
    R_N, R_E = _radii(0.5 * (L1 + L2))
    d_q = ((_isometric_latitude(L2) - _isometric_latitude(L1))
           * (1.0 + h_b / R_N) / (1.0 + h_b / R_E))
    d_M = _meridian_arc(L2) - _meridian_arc(L1) + h_b * d_L   # north distance
    if abs(d_L) > 1e-6:
        k = d_M / d_q
    else:
        # Along or near a parallel, d_M / d_q loses its digits to
        # cancellation; use the derivative at the mid-latitude,
        # k = dM/dq = (R_E + h)·cos L, good to about d_L².
        k = (R_E + h_b) * cos(0.5 * (L1 + L2))
    heading = float(np.degrees(np.arctan2(d_lambda, d_q)) % 360.0)
    return heading, float(np.hypot(d_M, k * d_lambda))
    # --8<-- [end:rhumb_line]


def _along_great_circle(pos, vel, geo, heading_deg, h_b, dt):
    """Bends a straight leg, built due north, onto a great circle.

    The horizontal velocity of each step is the one that takes the truth's
    forward-Euler step from one point of the great circle to the next, so
    the truth stays on it and ends on the leg's fix.

    Args:
        pos: The straight leg's NED positions, shape (N, 3) [m].
        vel: Its NED velocities, shape (N, 3) [m/s].
        geo: (L_b, lambda_b, h_b) of the truth at its start [rad, rad, m].
        heading_deg: Heading of the great circle there [deg].
        h_b: Height that the leg's length is measured at [m].
        dt: Sample interval [s].

    Returns:
        tuple: (pos, vel, heading_deg), the leg on the great circle, and
            its heading at the end [deg].

    Raises:
        ValueError: If the leg passes so close to a pole that its heading
            turns faster than NED axes can be flown in.
    """
    if len(pos) < 2:                    # less than half a step to go
        return pos, vel, heading_deg
    # --8<-- [start:along_great_circle]
    L_b, lambda_b, psi = follow_great_circle(
        np.degrees(geo[0]), np.degrees(geo[1]), heading_deg, pos[:, 0] - pos[0, 0], h_b)
    h = geo[2] - (pos[:-1, 2] - pos[0, 2])
    R_N, R_E = wgs84_radii(L_b[:-1])
    v_N = np.diff(L_b) * (R_N + h) / dt
    v_E = np.diff(lambda_b) * (R_E + h) * np.cos(L_b[:-1]) / dt
    # --8<-- [end:along_great_circle]
    if np.max(np.abs(np.diff(np.unwrap(psi)))) > _MAX_NORTH_TURN * dt:
        raise ValueError("the great circle passes too close to a pole to be flown in North, "
                         "East and Down; nav_frame=\"wander\" can fly it")
    pos, vel = pos.copy(), vel.copy()
    vel[:-1, 0], vel[:-1, 1] = v_N, v_E
    vel[-1, :2] = vel[-2, :2]
    pos[1:, :2] = pos[0, :2] + np.cumsum(vel[:-1, :2], axis=0) * dt
    return pos, vel, float(np.degrees(psi[-1])) % 360.0


def _advance_geodetic(geo, vel, dt):
    """Moves a geodetic position along a segment, as `TruthTrajectory` does.

    Integrates the segment's NED velocity through the local radii with
    the forward-Euler step of the truth, so the result is where the
    truth will be at the segment's last sample.

    Args:
        geo: (L_b, lambda_b, h_b) at the segment's first sample [rad, rad, m].
        vel: The segment's NED velocity, shape (N, 3) [m/s].
        dt: Sample interval [s].

    Returns:
        tuple[float, float, float]: (L_b, lambda_b, h_b) at the last sample.
    """
    L, lam, h = geo
    for v_N, v_E, v_D in vel[:-1].tolist():
        R_N, R_E = _radii(L)
        L, lam, h = (L + v_N / (R_N + h) * dt,
                     lam + v_E / ((R_E + h) * cos(L)) * dt,
                     h - v_D * dt)
    return L, lam, h


class _NedPosition(NamedTuple):
    """Where the truth is, for phases built in North, East and Down.

    `_WanderPosition` does the same in wander axes. The phases ask it for
    everything that depends on the frame: a heading is always measured from
    the frame's x axis, here North, and a straight segment follows the
    line that keeps one, here a rhumb line.
    """

    L_b: float
    lambda_b: float
    h_b: float

    # How far off a pattern's course an arrival still counts as on it [deg]
    on_course_deg = 1e-6

    def advance(self, vel, dt):
        """The position at the end of a segment (`_advance_geodetic`)."""
        return _NedPosition(*_advance_geodetic(self, vel, dt))

    def line_to(self, point, h_b=None):
        """(heading_deg, distance_m) of a straight segment to (lat_deg, lon_deg), at a height."""
        return _rhumb_line(np.degrees(self.L_b), np.degrees(self.lambda_b), point[0], point[1],
                           self.h_b if h_b is None else h_b)

    def line_from(self, point):
        """(heading_deg, distance_m) of the straight segment from a point to here."""
        return _rhumb_line(point[0], point[1], np.degrees(self.L_b), np.degrees(self.lambda_b),
                           self.h_b)

    def course_at(self, point, true_deg):
        """The heading, in this frame, of a true course at a point."""
        return true_deg

    def along_runway(self, site, distance_m, h_b):
        """(lat_deg, lon_deg) of a point on a runway (`_along_runway`)."""
        return _along_runway(site, distance_m, h_b)

    def leg_to(self, path, point, h_b):
        """(heading_deg, distance_m, bent) of a waypoint leg: bent when it isn't a straight segment."""
        if path == "rhumb":
            return *self.line_to(point, h_b), False
        return *great_circle(np.degrees(self.L_b), np.degrees(self.lambda_b), *point, h_b), True

    def bend(self, pos, vel, heading_deg, h_b, dt, max_turn):
        """Bends a leg laid out along the x axis onto its great circle (`_along_great_circle`)."""
        return _along_great_circle(pos, vel, self, heading_deg, h_b, dt)


class _WanderPosition:
    """Where the truth is, for phases built in wander axes, anywhere on the Earth.

    The same as `_NedPosition`, but headings are measured from the frame's
    x axis, and a straight segment is a great circle. The frame is carried
    along without turning, so over a long way round a course changes by a
    hair against it; each is worked out along the great circle from here.

    Args:
        C: C_e^w as the nine floats of its rows, one after another.
        h_b: Geodetic height [m].
    """

    # Straight flight before a rhumb leg leaves the rhumb line here, so a leg
    # laid out on a pattern's course arrives a little off it: by 0.24° at
    # 89° N, for a leg of 2 km. Going round to join would take minutes.
    on_course_deg = 0.5

    def __init__(self, C, h_b):
        self.C, self.h_b = C, h_b

    def advance(self, vel, dt):
        """The position at the end of a segment, stepped as `_fly_wander` steps the truth."""
        C, h = self.C, self.h_b
        for v_x, v_y, v_D in vel[:-1].tolist():
            omega_x, omega_y, _ = _transport_rate_w_scalar(v_x, v_y, C, h)
            C, h = _advance_wander_scalar(C, omega_x * dt, omega_y * dt), h - v_D * dt
        return _WanderPosition(C, h)

    def _path_to(self, point, h_b):
        up = -wander_matrix(np.radians(point[0]), np.radians(point[1]), 0.0)[2]
        return _shortest_path(np.reshape(self.C, (3, 3)), up, h_b)

    def line_to(self, point, h_b=None):
        heading, distance_m, _ = self._path_to(point, self.h_b if h_b is None else h_b)
        return float(np.degrees(heading)) % 360.0, distance_m

    def line_from(self, point):
        # Straight on, so the heading is the same at both ends
        heading_deg, distance_m = self.line_to(point)
        return (heading_deg + 180.0) % 360.0, distance_m

    def course_at(self, point, true_deg):
        # The course as a direction in ECEF, seen from the axes carried there.
        # No wander angle is needed, so the point can be a pole.
        _, _, C_end = self._path_to(point, self.h_b)
        ahead, right, _ = C_end @ wander_matrix(np.radians(point[0]), np.radians(point[1]),
                                                np.radians(true_deg))[0]
        return float(np.degrees(np.arctan2(right, ahead))) % 360.0

    def along_runway(self, site, distance_m, h_b):
        heading_deg = float(site["heading_deg"]) + (180.0 if distance_m < 0.0 else 0.0)
        L_b, lambda_b, _ = follow_great_circle(float(site["lat_deg"]), float(site["lon_deg"]),
                                               heading_deg, [abs(distance_m)], h_b)
        return float(np.degrees(L_b[0])), float(np.degrees(lambda_b[0]))

    def leg_to(self, path, point, h_b):
        L_b, lambda_b, psi_nw = wander_position(np.reshape(self.C, (3, 3)))
        if (path == "great_circle"
                or min(np.cos(L_b), np.cos(np.radians(point[0]))) < _RHUMB_AT_POLE):
            return *self.line_to(point, h_b), False
        true_deg, distance_m = _rhumb_line(np.degrees(L_b), np.degrees(lambda_b), *point, h_b)
        return float(true_deg - np.degrees(psi_nw)) % 360.0, distance_m, True

    def bend(self, pos, vel, heading_deg, h_b, dt, max_turn):
        """Bends a leg laid out along the x axis onto its rhumb line.

        Args:
            pos: The straight leg's positions, shape (N, 3) [m].
            vel: Its velocities, shape (N, 3) [m/s].
            heading_deg: Its heading here [deg].
            h_b: Not used; `_NedPosition.bend` needs it.
            dt: Sample interval [s].
            max_turn: The fastest it may turn [rad/s].

        Returns:
            tuple: (pos, vel, heading_deg), the leg on the rhumb line, and
                its heading at the end [deg].

        Raises:
            ValueError: If the rhumb line turns faster than `max_turn`, as
                it does close to a pole.
        """
        if len(pos) < 2:                    # less than half a step to go
            return pos, vel, heading_deg
        # --8<-- [start:along_rhumb_line]
        true = np.radians(heading_deg) + float(wander_position(np.reshape(self.C, (3, 3))).psi_nw)
        C, h, v = self.C, self.h_b, vel.copy()
        for k, (v_h, _, v_D) in enumerate(vel.tolist()):
            v_N, v_E = v_h * cos(true), v_h * sin(true)
            v_x, v_y = _wander_axes(v_N, v_E, C[2], C[5])
            # The meridians converge, so to keep its heading from North the
            # leg turns in these axes, at -lambda_dot sin L_b
            cos_L = max(sqrt(C[2] * C[2] + C[5] * C[5]), _AT_POLE)
            turn = v_E * C[8] / ((_radii(np.arctan2(-C[8], cos_L))[1] + h) * cos_L)
            if abs(turn) > max_turn:
                raise ValueError("the rhumb line passes so close to a pole that it turns more "
                                 "tightly than `defaults.bank_angle_deg` allows; use "
                                 "`path: great_circle`")
            if k == len(vel) - 1:
                v[k, :2] = v_x, v_y
                break
            half = 0.5 * turn * dt          # the direction halfway through the step
            v_x, v_y = v_x * cos(half) - v_y * sin(half), v_y * cos(half) + v_x * sin(half)
            v[k, :2] = v_x, v_y
            omega_x, omega_y, _ = _transport_rate_w_scalar(v_x, v_y, C, h)
            C, h = _advance_wander_scalar(C, omega_x * dt, omega_y * dt), h - v_D * dt
        # --8<-- [end:along_rhumb_line]
        pos = pos.copy()
        pos[1:, :2] = pos[0, :2] + np.cumsum(v[:-1, :2], axis=0) * dt
        return pos, v, float(np.degrees(np.arctan2(v[-1, 1], v[-1, 0]))) % 360.0


def _start_position(nav_frame, lat_deg, lon_deg, h_b):
    """Where a mission starts, in the frame its phases are built in.

    The wander axes start as North, East and Down, so the start's heading
    is the same in both; at a pole, North is along the meridian `lon_deg`.
    """
    L_b, lambda_b = np.radians(lat_deg), np.radians(lon_deg)
    if nav_frame == "ned":
        return _NedPosition(L_b, lambda_b, h_b)
    return _WanderPosition(tuple(wander_matrix(L_b, lambda_b, 0.0).ravel().tolist()), h_b)


def _join(segments):
    """Joins consecutive segments, each starting where the last one ended.

    The shared sample keeps its position once. Its velocity becomes the
    next segment's first velocity, because the truth's forward-Euler step
    from a sample uses that sample's velocity: the step after a climb
    must be the next segment's, or it climbs one step too far. A segment
    of a single sample has no step and is left out.

    Args:
        segments: (pos, vel) pairs, NED arrays of shape (N, 3).

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: The joined (pos, vel).
    """
    # --8<-- [start:join_segments]
    pos, vel = [segments[0][0]], [segments[0][1].copy()]
    for p, v in segments[1:]:
        if len(p) < 2:
            continue
        vel[-1][-1] = v[0]
        pos.append(p[1:])
        vel.append(v[1:].copy())
    # --8<-- [end:join_segments]
    return np.vstack(pos), np.vstack(vel)


# =========================================================================
# 3. YAML-driven trajectory builder
# =========================================================================
class MissionTrajectory(NamedTuple):
    """Result of building a mission from its YAML definition.

    Attributes:
        truth: Truth trajectory over the whole mission.
        v_sprint: Sprint-leg speed [m/s] if a Mach-targeted speed_ramp
            phase is present, else None.
        R_turn: Turn radius [m] of the first coordinated turn
            encountered, else None.
    """

    truth: TruthTrajectory
    v_sprint: float | None
    R_turn: float | None


def build_trajectory(yaml_path: str, tau_i: float | None = None,
                     oversample: int | None = None,
                     nav_frame: Literal["ned", "wander"] = "ned") -> MissionTrajectory:
    """Builds a phase-by-phase truth trajectory from a YAML mission definition.

    Each phase in the YAML maps to a helper function; fields omitted
    from a phase are inherited from the running state (heading, speed,
    altitude).

    Args:
        yaml_path: Path to the YAML mission-phase definition file.
        tau_i: Sample interval [s]. When None, defaults to the file's
            `simulation_time.dt_s` value.
        oversample: When None (the default), the truth IMU outputs are the
            exact inverse of the basic strapdown update. When an integer M,
            the mission is built at tau_i/M and the IMU outputs are the
            averages over each interval tau_i, as an integrating IMU
            reports them; see `TruthTrajectory`.
        nav_frame: The axes to fly the mission in: "ned", or "wander" for a
            mission that starts at, crosses or comes near a pole. In wander
            axes turns, patterns and landings keep their shape anywhere, and
            the truth is one that `TruthTrajectory.from_wander_profile`
            gives. Give the navigator the same `nav_frame`. Defaults to
            "ned".

    Returns:
        MissionTrajectory: (truth, v_sprint, R_turn); unpacks
            positionally as ``truth, v_sprint, R_turn = build_trajectory(...)``.

    Raises:
        ConfigError: A ValueError naming the file and line, if the file
            can't be read or breaks a rule of the mission reference: for
            example a missing key, an on-ground start whose first phase is
            not a `ground_roll`, a `ground_roll` anywhere else, an unrecognized
            phase `type`, or a `speed_end_mach` speed_ramp phase before any
            `climb` or `waypoint` phase has set the altitude. A leg too
            short to level off at its waypoint also raises ConfigError. See
            `ins_sim.config.checks.read_mission`.

    Examples:
        The packaged mission at coarse 5 s steps (each phase is sampled on
        whole steps, so coarse sampling shortens it slightly):

        >>> from ins_sim.config import default_trajectory_path
        >>> from ins_sim.trajectory.kinematics import build_trajectory
        >>> truth, v_sprint, R_turn = build_trajectory(str(default_trajectory_path()), tau_i=5.0)
        >>> round(float(truth.t[-1]) / 60)          # minutes of flight
        77
    """
    cfg = read_mission(yaml_path, need_dt=tau_i is None, nav_frame=nav_frame)
    return build_trajectory_from_config(cfg, tau_i=tau_i, oversample=oversample,
                                        nav_frame=nav_frame)


def build_trajectory_from_config(cfg: dict, tau_i: float | None = None,
                                 oversample: int | None = None,
                                 nav_frame: Literal["ned", "wander"] = "ned"
                                 ) -> MissionTrajectory:
    """Builds the truth trajectory of a mission that has already been read and checked.

    `build_trajectory` reads a file and calls this; the mission model's
    `ins_sim.config.mission.build` does the same for a mission in memory.

    Args:
        cfg: The mapping `ins_sim.config.checks.read_mission` or
            `read_mission_text` returns: format 2, checked, with every
            default filled in. It is not checked again.
        tau_i: Sample interval [s]. When None, the mission's
            `simulation_time.dt_s`, which must then be a finite number
            above 0.
        oversample: As for `build_trajectory`.
        nav_frame: As for `build_trajectory`. A mission with a position at a
            pole needs "wander", here and when it is read.

    Returns:
        MissionTrajectory: (truth, v_sprint, R_turn), as `build_trajectory`
            returns it.

    Raises:
        ValueError: If `tau_i` is None and the mission has no usable
            `simulation_time.dt_s`, or `nav_frame` is not one of the two.
            A mission that can't be flown is a `ConfigError`, as for
            `build_trajectory`.
    """
    check_nav_frame(nav_frame)
    if tau_i is None:
        dt_s = (cfg.get("simulation_time") or {}).get("dt_s")
        if (isinstance(dt_s, bool) or not isinstance(dt_s, (int, float))
                or not np.isfinite(dt_s) or dt_s <= 0):
            raise ValueError("no time step: give tau_i, or a simulation_time.dt_s above 0 "
                             "in the mission")
        tau_i = float(dt_s)

    tau_p = tau_i / (oversample or 1)       # the phases are built at this step
    flown = _fly_phases(cfg, tau_p, nav_frame)
    lat0_deg, lon0_deg, alt0_msl = flown.origin
    if nav_frame == "wander":
        truth = TruthTrajectory.from_wander_profile(flown.vel, tau_i, lat0_deg, lon0_deg,
                                                    alt0_msl, oversample=oversample)
        truth.landings = _landing_gates(cfg, truth, flown.phase_first)
        return MissionTrajectory(truth, flown.v_sprint, flown.R_turn)

    g_ref = normal_gravity(np.deg2rad(lat0_deg), alt0_msl)
    # An oversampled truth is integrated sample by sample, so first-order
    # differences at the ends would show up as a jump in roll there.
    euler = _euler_from_velocity(flown.vel, tau_p, g_ref,
                                 edge_order=1 if oversample is None else 2)

    # The departure elevation is given above mean sea level; with no geoid
    # model it is used directly as the geodetic height h_b.
    truth = TruthTrajectory(flown.pos, flown.vel, euler, tau_i,
                            L_b0_deg=lat0_deg, lambda_b0_deg=lon0_deg,
                            h_b0=alt0_msl, oversample=oversample)
    truth.landings = _landing_gates(cfg, truth, flown.phase_first)
    return MissionTrajectory(truth, flown.v_sprint, flown.R_turn)


def _last_crossing(x, level):
    """Where x last falls through a level, in samples from its first, interpolated.

    When x never reaches the level, it is where x is closest to it, and
    when x ends at or above it, the last sample.
    """
    above = np.flatnonzero(x >= level)
    if len(above) == 0:                     # a gate a hair outside the track
        return float(np.argmax(x))
    k = int(above[-1])
    if k == len(x) - 1:                     # a coarse truth can end before the gate
        return float(k)
    return k + float((x[k] - level) / (x[k] - x[k + 1]))


# An ILS localizer's full-scale deflection: 350 ft to each side at the
# threshold (FAA AIM 1-1-9), and never more than 3° (ICAO Annex 10,
# 3.1.3.7.1: a course sector of 6° at most).
_LOCALIZER_HALF_WIDTH = 350.0 * _FT
_LOCALIZER_MAX_ANGLE = np.radians(3.0)
# Assumed: how far past the end of the runway the antenna stands, and the
# length of a runway whose length isn't known.
_LOCALIZER_SETBACK = 1000.0 * _FT
_ASSUMED_RUNWAY_FT = 10_000.0


def _localizer_limit(before_threshold, distance, length_ft):
    """The azimuth limit that matches a localizer's full-scale deflection at the gate.

    A localizer's angle is measured from its antenna, past the far end of
    the runway, and set to reach `_LOCALIZER_HALF_WIDTH` to each side at the
    threshold, but at most `_LOCALIZER_MAX_ANGLE`. A landing's azimuth is
    measured from the aim point, much nearer, so the same width is a
    larger angle.

    Args:
        before_threshold: Distance from the gate to the threshold [m].
        distance: Distance from the gate to the aim point [m].
        length_ft: Length of the runway [ft], or None when it isn't known.

    Returns:
        float: The limit, seen from the aim point [rad].
    """
    antenna = (length_ft or _ASSUMED_RUNWAY_FT) * _FT + _LOCALIZER_SETBACK
    slope = min(_LOCALIZER_HALF_WIDTH / antenna, np.tan(_LOCALIZER_MAX_ANGLE))
    return float(np.arctan2(slope * (antenna + before_threshold), distance))


def _ecef(up, h_b):
    """The ECEF position [m] at a height, from the unit vector along the vertical, shape (..., 3)."""
    R_E = WGS84_A / np.sqrt(1.0 - WGS84_E2 * up[..., 2:] ** 2)
    return (R_E * [1.0, 1.0, 1.0 - WGS84_E2] + np.asarray(h_b)[..., None]) * up


def _between(samples, t, tau_i):
    """A truth's samples at time t [s], interpolated between the two around it."""
    k = min(max(int(t / tau_i), 0), len(samples) - 2)
    part = t / tau_i - k
    return (1.0 - part) * samples[k] + part * samples[k + 1]


def _landing_gates(cfg, truth, phase_first):
    """Finds where the truth passes each landing's decision-height gate.

    Args:
        cfg: The checked mission, as for `build_trajectory_from_config`.
        truth: The mission's truth.
        phase_first: The profile sample each phase starts on, one per phase.

    Returns:
        tuple[LandingGate, ...]: One gate per landing, in the order flown.
    """
    every = truth.oversample or 1           # profile samples per truth sample
    gates = []
    for i, phase in enumerate(cfg["phases"]):
        if phase["type"] != "landing":
            continue
        approach = {**LANDING_SECTIONS["approach"], **(phase.get("approach") or {})}
        limits = landing_limits(phase, cfg["defaults"])
        site = phase["site"]
        heading = np.radians(float(site["heading_deg"]))
        tan_gamma = np.tan(np.radians(float(approach["glide_path_deg"])))
        height = float(limits["decision_height_ft"]) * _FT
        crossing = float(approach["threshold_crossing_height_ft"]) * _FT
        before_threshold = (height - crossing) / tan_gamma

        # How far before the threshold each sample of the landing is. The
        # join may cross the gate's distance on the way out, so the gate is
        # the last crossing inward.
        first = phase_first[i] // every
        end = -(-phase_first[i + 1] // every) + 1 if i + 1 < len(phase_first) else None
        lat = np.radians(float(site["lat_deg"]))
        R_N, R_E = _radii(lat)
        d_lambda = truth.lambda_b[first:end] - np.radians(float(site["lon_deg"]))
        d_lambda = (d_lambda + np.pi) % (2.0 * np.pi) - np.pi
        h = float(site["elevation_ft"]) * _FT + height
        before = -((truth.L_b[first:end] - lat) * (R_N + h) * np.cos(heading)
                   + d_lambda * (R_E + h) * np.cos(lat) * np.sin(heading))
        if truth.nav_frame == "wander":
            # The longitude can't be used near a pole: along the runway in ECEF
            C_e_r = wander_matrix(lat, np.radians(float(site["lon_deg"])), heading)
            before = (_ecef(-C_e_r[2], h) - _ecef(-truth.C_e_w[first:end, 2], h)) @ C_e_r[0]
        t = truth.t[first] + _last_crossing(before, before_threshold) * truth.tau_i
        if truth.nav_frame == "wander":
            # North at the gate, a kilometre away, isn't the runway's close to a pole
            at = wander_position(_between(truth.C_e_w, float(t), truth.tau_i))
            heading = (heading + meridian_convergence(lat, np.radians(float(site["lon_deg"])),
                                                      at.L_b, at.lambda_b)) % (2.0 * np.pi)

        distance = float(height / tan_gamma)
        azimuth_limit = limits["azimuth_limit_deg"]
        length_ft = site.get("length_ft") if "runway" in phase else None
        gates.append(LandingGate(
            # On one line, as in the checker's messages; a blank label names nothing
            phase=i, label=" ".join(phase.get("label", "").split()) or None,
            t=float(t), heading=float(heading),
            distance=distance, height=height,
            azimuth_limit=(_localizer_limit(before_threshold, distance, length_ft)
                           if azimuth_limit is None else float(np.radians(float(azimuth_limit)))),
            elevation_limit=float(np.radians(float(limits["elevation_limit_deg"])))))
    return tuple(gates)


class _Flown(NamedTuple):
    """A mission's phases flown one after another, before the attitude and the IMU outputs.

    Attributes:
        pos: NED position from the start, as the phases lay it out,
            shape (N, 3) [m].
        vel: NED velocity, smoothed, shape (N, 3) [m/s]. The truth's
            position is integrated from it. Both are in wander axes when
            the phases are.
        origin: (lat_deg, lon_deg, altitude above mean sea level [m]) of
            the start.
        phase_first: The sample each phase starts on, one per phase. The
            first is above 0 after an airborne start, which flies level
            before it.
        phase_speeds: (start, end) speed of each phase along its path
            [m/s]: the speed the phase before it ended at, and its own.
            The samples aren't used, as the smoothing changes them, and a
            segment of one step is flown off its speed to fit its length.
        patterns: (phase index, first sample, last sample) of each
            waypoint pattern, from its fix.
        v_sprint: As for `MissionTrajectory`.
        R_turn: As for `MissionTrajectory`.
    """

    pos: np.ndarray
    vel: np.ndarray
    origin: tuple[float, float, float]
    phase_first: list[int]
    phase_speeds: list[tuple[float, float]]
    patterns: list[tuple[int, int, int]]
    v_sprint: float | None
    R_turn: float | None


def _check_poles(cfg):
    """Refuses a mission with a position at a pole, where NED axes can't be."""
    # Only the positions flown: the checker ignores keys it doesn't know,
    # so one with the same name elsewhere can hold anything.
    start = cfg["start"]
    places = [start["airborne" if "airborne" in start else "on_ground"]]
    for phase in cfg["phases"]:
        if phase["type"] == "waypoint":
            places.append(phase)
        elif phase["type"] == "landing":
            places.append(phase["site"])
    for place in places:
        if abs(place["lat_deg"]) >= 90:
            raise ConfigError(cfg.source_name, getattr(place, "key_lines", {}).get("lat_deg"),
                              f"`lat_deg` {place['lat_deg']!r} {NEEDS_WANDER}")


def _fly_phases(cfg, tau_i, nav_frame="ned"):
    """Flies a mission's phases: the part the truth and the track preview share.

    Args:
        cfg: The checked mission, as for `build_trajectory_from_config`.
        tau_i: Sample interval of the phases [s].
        nav_frame: The axes to build them in, "ned" or "wander". Defaults to
            "ned".

    Returns:
        _Flown: The motion, and where its phases and patterns start.
    """
    FT = 0.3048
    KT = 0.514444
    NM = 1852.0
    g0 = 9.80665

    phases = cfg["phases"]
    if nav_frame == "ned":
        _check_poles(cfg)

    # read_mission has checked the file: an on-ground start is followed by
    # its ground roll and an airborne one has none, each phase has its keys,
    # and a Mach speed follows an altitude.

    # read_mission returns format 2, converting a format 1 file. The flat
    # NED frame of the phases has its origin at the start.
    airborne     = "airborne" in cfg["start"]
    dep          = cfg["start"]["airborne" if airborne else "on_ground"]
    lat0_deg     = float(dep["lat_deg"])
    lon0_deg     = float(dep["lon_deg"])
    alt0_msl     = float(dep["alt_ft" if airborne else "elevation_ft"]) * FT
    hdg0_deg     = float(dep["heading_deg"])
    nav_bank_deg = float(cfg["defaults"]["bank_angle_deg"])

    # An airborne start's altitude fixes the speed of sound for a Mach
    # speed_ramp before any climb or waypoint.
    ALT_CRUISE     = alt0_msl if airborne else None
    ALT_NED_CRUISE = None
    v_sprint       = None
    R_turn_global  = None

    # An on-ground start is at rest until its ground roll; an airborne one
    # flies on at its heading and speed.
    state = {
        "hdg_deg":  hdg0_deg if airborne else None,
        "speed":    float(dep["speed_kt"]) * KT if airborne else 0.0,
        "alt_ned":  0.0,
        "pos_last": np.zeros(3) if airborne else None,
    }
    # Where the truth is at the end of the phases built so far: legs are
    # aimed from here, not from the flat offset. Every heading in the state is
    # measured from the frame's x axis, which starts out as North.
    geo = _start_position(nav_frame, lat0_deg, lon0_deg, alt0_msl)

    segments = []
    at = 0                                  # the last sample built so far
    phase_first, phase_speeds, patterns = [], [], []
    _att_sigma = max(1.0, _SIGMA_T / tau_i)   # velocity smoothing, below [samples]
    radius = int(4 * _att_sigma + 0.5)         # scipy rounds the kernel radius

    if airborne:
        # Steady, level flight at the start's heading and speed, long enough
        # that the smoothing (4 sigma each way) can't carry the first phase
        # back to the first three samples, which the starting heading rate
        # uses (np.gradient with edge_order=2 for an oversampled truth). The
        # first sample is then exactly the start, with no roll.
        lead_steps = radius + 3
        pos, vel = _straight(state["pos_last"], hdg0_deg,
                             state["speed"] * lead_steps * tau_i, state["speed"], tau_i)
        segments.append((pos, vel))
        state["pos_last"] = pos[-1]
        geo = geo.advance(vel, tau_i)
        at = len(pos) - 1

    fixes = []
    level_needed_s = 0.0
    after_climb = False

    def misses_fix(parts):
        # The Gaussian at the fix sees just this window. Leave shallow
        # entries alone when smoothing already keeps them within 1 m.
        end, target, _ = fixes[-1]
        start = max(0, end - radius)
        down = np.concatenate([part[:-1, 2] for part, _ in segments] + parts)
        window = down[start:end + radius + 1]
        return abs(gaussian_filter1d(window, _att_sigma)[end - start] - target) > 1.0

    # Each landing's flare and what it does on the runway are left as they
    # are built, not smoothed: (first sample, sample the smoothing resumes at).
    unsmoothed = []
    # A touch and go's roll, or a stop's wait before the next phase, is
    # steady for longer than the smoothing reaches (4 sigma), so smoothing
    # what follows doesn't reach back into the landing.
    settle_steps = radius + 1
    for i, phase in enumerate(phases):
        ptype = phase["type"]
        phase_first.append(at)
        speed_before = state["speed"]

        if ptype == "ground_roll":
            v_final = float(phase["speed_final_kt"]) * KT
            # The start's heading, or after a landing that stops, the runway's
            hdg_deg = hdg0_deg if state["pos_last"] is None else state["hdg_deg"]
            pos, vel = _ground_roll(hdg_deg, v_final, float(phase["run_length_m"]), tau_i,
                                    entry=state["pos_last"])
            state["hdg_deg"] = hdg_deg
            state["speed"]   = v_final

        elif ptype == "takeoff":
            v_end_val = float(phase["speed_kt"]) * KT
            hdg_deg = state["hdg_deg"]         # the takeoff holds the runway heading
            pos, vel = _takeoff(
                state["pos_last"], hdg_deg, state["speed"],
                float(phase["pitch_deg"]), v_end_val,
                float(phase["duration_s"]), tau_i)
            state["hdg_deg"] = hdg_deg
            state["speed"]   = v_end_val

        elif ptype == "climb":
            ALT_CRUISE     = float(phase["to_altitude_ft"]) * FT
            ALT_NED_CRUISE = -(ALT_CRUISE - alt0_msl)
            climb_speed    = float(phase["speed_kt"]) * KT
            pos, vel = _climb(
                state["pos_last"], state["hdg_deg"], climb_speed,
                state["pos_last"][2], ALT_NED_CRUISE,
                pitch_deg=float(phase["pitch_deg"]), dt=tau_i)
            if len(pos) > 1:
                # Keep an explicit climb from smoothing back across a fix.
                if level_needed_s > 0 and not after_climb:
                    level_m = state["speed"] * ceil(level_needed_s / tau_i) * tau_i
                    level = _straight(state["pos_last"], state["hdg_deg"],
                                      level_m, state["speed"], tau_i)
                    pos += level[0][-1] - state["pos_last"]
                    pos, vel = _join([level, (pos, vel)])
                # At three sigma the previous acceleration pulse is down to 1%.
                level_needed_s = 3 * _SIGMA_T
                after_climb = True
            state["speed"]   = climb_speed

        elif ptype == "waypoint":
            waypoint = len(fixes) + 1
            wp_lat   = float(phase["lat_deg"])
            wp_lon   = float(phase["lon_deg"])
            wp_alt_m = float(phase["alt_ft"]) * FT
            # speed_kt is optional: without it the leg is flown at the
            # current speed (e.g. a sprint speed set by a preceding
            # speed_ramp), avoiding a nonphysical speed step at the
            # turn exit.
            wp_speed = (float(phase["speed_kt"]) * KT
                        if "speed_kt" in phase else state["speed"])
            wp_alt_ned = -(wp_alt_m - alt0_msl)

            # Turn onto the leg, then fly the rhumb line, or the great
            # circle, from the turn exit to the fix. Where the turn ends
            # depends on the heading it turns to, so the heading is refined
            # until the line from the exit points the way the turn ended up.
            # The turn's direction is set by the first estimate and its angle
            # refined continuously, past 180° if need be: re-choosing the shorter
            # way each pass would flip a near-reversal from side to side.
            R_nav = state["speed"] ** 2 / (g0 * np.tan(np.radians(nav_bank_deg)))
            if R_turn_global is None:
                R_turn_global = R_nav
            path_line = phase.key_lines["path" if "path" in phase else "lat_deg"]
            leg_path = phase.get("path", cfg["defaults"]["path"])

            def aim(from_):
                """Heading and length of the leg to the fix from a position of the truth."""
                try:
                    return from_.leg_to(leg_path, (wp_lat, wp_lon), 0.5 * (from_.h_b + wp_alt_m))
                except ValueError as exc:
                    raise ConfigError(cfg.source_name, path_line,
                                      f"waypoint {waypoint}: {exc}") from exc

            # --8<-- [start:leg_aim]
            bearing_deg, *_ = aim(geo)
            turn_deg = (bearing_deg - state["hdg_deg"] + 180.0) % 360.0 - 180.0
            for _ in range(20):
                pos_t, vel_t, _ = _turn(
                    state["pos_last"], state["hdg_deg"], None,
                    state["speed"], state["alt_ned"], R_nav, tau_i,
                    delta_deg=turn_deg)
                geo_x = geo.advance(vel_t, tau_i)
                bearing_deg, dist_h_m, bent = aim(geo_x)
                change = (bearing_deg - state["hdg_deg"] - turn_deg + 180.0) % 360.0 - 180.0
                turn_deg += change
                if abs(change) < 1e-4:
                    break
            # --8<-- [end:leg_aim]
            # The turn ends on the leg's heading, on a whole sample, and the
            # leg is flown on its line from there. One that isn't straight in
            # this frame, a great circle in NED or a rhumb line in wander
            # axes, is laid out along x first, and then bent onto its line.
            exit_hdg = 0.0 if bent else bearing_deg
            state["hdg_deg"] = bearing_deg

            # Fly to waypoint (with altitude change if needed)
            alt_diff = wp_alt_ned - state["alt_ned"]
            if abs(alt_diff) > 1e-8:
                try:
                    pos_s, vel_s = _waypoint_slope(
                        pos_t[-1], exit_hdg, dist_h_m, wp_speed, alt_diff,
                        cfg["defaults"], tau_i,
                        max(0.0, level_needed_s - (len(pos_t) - 1) * tau_i))
                except ValueError as exc:
                    if abs(alt_diff) > 1.0:
                        raise ConfigError(cfg.source_name, phase.key_lines["alt_ft"],
                                          f"waypoint {waypoint}: {exc}") from exc
                    # A climb shorter than half a step can leave a small residual.
                    pos_s, vel_s = _straight(pos_t[-1], exit_hdg, dist_h_m, wp_speed, tau_i)
            else:
                pos_s, vel_s = _straight(pos_t[-1], exit_hdg, dist_h_m, wp_speed, tau_i)

            if bent:
                try:
                    pos_s, vel_s, state["hdg_deg"] = geo_x.bend(
                        pos_s, vel_s, bearing_deg, 0.5 * (geo_x.h_b + wp_alt_m), tau_i,
                        g0 * np.tan(np.radians(nav_bank_deg)) / wp_speed)
                except ValueError as exc:
                    raise ConfigError(cfg.source_name, path_line,
                                      f"waypoint {waypoint}: {exc}") from exc

            ALT_CRUISE     = wp_alt_m
            state["speed"]   = wp_speed

            # Concatenate turn + transit into one block
            sub_pos, sub_vel = _join([(pos_t, vel_t), (pos_s, vel_s)])
            state["alt_ned"] = float(sub_pos[-1, 2])   # an orbit flies at the leg's end

            fixes.append((at + len(sub_pos) - 1, wp_alt_ned, phase.key_lines["alt_ft"]))
            level_needed_s = 2 * _SIGMA_T
            after_climb = False

            # Optional pattern on arrival, entered at the fix
            pattern = phase.get("pattern")
            if pattern is not None:
                pos_p, vel_p, state["hdg_deg"], v_exit, alt_exit_m = _fly_pattern(
                    pattern, sub_pos[-1], geo.advance(sub_vel, tau_i),
                    state["hdg_deg"], state["speed"], state["alt_ned"], wp_alt_m,
                    (wp_lat, wp_lon), nav_bank_deg, alt0_msl, tau_i)
                if vel_p[0, 2] and misses_fix([sub_pos[:-1, 2], pos_p[:, 2]]):
                    _level_entry(pos_p, vel_p, tau_i, cfg["defaults"], level_needed_s)
                if R_turn_global is None:
                    R_turn_global = _pattern_radius(pattern, state["speed"], v_exit,
                                                    nav_bank_deg)
                state["speed"] = v_exit
                ALT_CRUISE     = alt_exit_m
                level_needed_s = max(0.0, level_needed_s - (len(pos_p) - 1) * tau_i)
                fix_at = at + len(sub_pos) - 1
                patterns.append((i, fix_at, fix_at + len(pos_p) - 1))
                sub_pos, sub_vel = _join([(sub_pos, sub_vel), (pos_p, vel_p)])

            pos = sub_pos
            vel = sub_vel

        elif ptype == "speed_ramp":
            v_start = state["speed"]
            if "speed_end_mach" in phase:
                v_end_val = mach_to_speed(float(phase["speed_end_mach"]), ALT_CRUISE)
                v_sprint = v_end_val
            else:
                v_end_val = float(phase["speed_end_kt"]) * KT
            pos, vel = _speed_ramp(
                state["pos_last"], state["hdg_deg"],
                v_start, v_end_val, state["alt_ned"],
                dur=float(phase["duration_s"]), dt=tau_i)
            state["speed"] = v_end_val
            level_needed_s = max(0.0, level_needed_s - (len(pos) - 1) * tau_i)

        elif ptype == "landing":
            # The approach, down to crossing the threshold, the flare to
            # touching down, and then the runway: a stop, a roll before the
            # takeoff of a touch and go, or nothing when the mission ends.
            approach = {**LANDING_SECTIONS["approach"], **(phase.get("approach") or {})}
            touchdown = {**LANDING_SECTIONS["touchdown"], **(phase.get("touchdown") or {})}
            plan = _flare_plan(approach, touchdown, tau_i)
            try:
                pos_a, vel_a, R_app, faf = _approach(
                    state["pos_last"], geo, state["hdg_deg"], state["speed"], state["alt_ned"],
                    phase["site"], approach, nav_bank_deg,
                    float(cfg["defaults"]["max_climb_angle_deg"]),
                    float(cfg["defaults"]["max_descent_angle_deg"]), alt0_msl, tau_i,
                    glide_end_m=plan["start_m"])
            except ValueError as exc:       # in wander axes, a runway almost opposite
                raise ConfigError(cfg.source_name,
                                  phase.key_lines["runway" if "runway" in phase else "site"],
                                  f"phase {i + 1} (landing): {exc}") from exc
            if level_needed_s > 0 and not after_climb and misses_fix([pos_a[:, 2]]):
                # Keep the centreline join and the glide path from the FAF.
                _level_entry(pos_a[:faf + 1], vel_a[:faf + 1], tau_i, cfg["defaults"], level_needed_s)
            pos_t, vel_t = _flare(pos_a[-1], geo.advance(vel_a, tau_i),
                                  phase["site"], touchdown, plan, alt0_msl, tau_i)
            flare_at = at + len(pos_a) - 1
            touchdown_at = flare_at + len(pos_t) - 1
            runway_deg = float(np.degrees(np.arctan2(vel_t[-1, 1], vel_t[-1, 0])))
            v_td = float(np.hypot(vel_t[-1, 0], vel_t[-1, 1]))
            after = phase.get("after_touchdown", "stop")
            parts = [(pos_a, vel_a), (pos_t, vel_t)]
            resume = None                   # the end: nothing follows to smooth
            if after == "stop":
                parts.append(_rollout(pos_t[-1], runway_deg, v_td,
                                      float(phase.get("rollout_decel_mps2", ROLLOUT_DECEL_MPS2)), tau_i))
                resume = touchdown_at + len(parts[-1][0]) - 1
                if i + 1 < len(phases):     # at rest before the next phase
                    rest = parts[-1][0][-1]
                    parts.append((np.tile(rest, (settle_steps + 1, 1)),
                                  np.zeros((settle_steps + 1, 3))))
                state["speed"] = 0.0
            elif after == "touch_and_go":
                parts.append(_straight(pos_t[-1], runway_deg, v_td * settle_steps * tau_i,
                                       v_td, tau_i))
                resume = touchdown_at
                state["speed"] = v_td
            else:
                state["speed"] = float(touchdown["speed_kt"]) * KT
            unsmoothed.append((flare_at, resume))
            pos, vel = _join(parts)
            level_needed_s = 0.0
            after_climb = False
            if R_turn_global is None:
                R_turn_global = R_app
            state["hdg_deg"] = runway_deg
            ALT_CRUISE = alt0_msl - float(pos[-1, 2])
        else:
            raise ValueError(f"Unknown phase type: {ptype!r}")

        segments.append((pos, vel))
        at += len(pos) - 1                  # phases share the sample they meet on
        phase_speeds.append((float(speed_before), float(state["speed"])))
        state["pos_last"] = pos[-1]
        # The altitude reached, not the one aimed for: a climb of under half
        # a step, or a level leg within 1 m, leaves the two apart.
        state["alt_ned"] = float(pos[-1, 2])
        geo = geo.advance(vel, tau_i)

    all_pos, all_vel = _join(segments)

    # Smooth velocity to eliminate C1 kinks at phase boundaries.
    # Sigma ~2 s → roll/pitch transitions over 4–6 s, matching transport-category dynamics.
    # A landing's flare and runway are left as they are built: smoothed,
    # the flare's curve would lift the path by a metre and more and blur
    # the touchdown. The smoothing stops on the glide path before it and
    # resumes on the runway after it, where the velocity is steady.
    # --8<-- [start:velocity_smoothing]
    # Keep fractional samples so 0.3 s and 1.5 s steps also get a 2 s width.
    start = 0
    for first, resume in unsmoothed + [(len(all_vel), None)]:
        if first > start:
            all_vel[start:first] = gaussian_filter1d(all_vel[start:first],
                                                     sigma=_att_sigma, axis=0)
        if resume is None:
            break
        start = resume
    # --8<-- [end:velocity_smoothing]

    # Integrate the smoothed vertical velocity up to the first arrival,
    # before a pattern can take the aircraft back over the same fix.
    if fixes:
        down = np.r_[0.0, np.cumsum(all_vel[:-1, 2]) * tau_i]
        for waypoint, (end, target, line) in enumerate(fixes, 1):
            if abs(down[end] - target) > 1.0:
                raise ConfigError(cfg.source_name, line,
                                  f"waypoint {waypoint}: smoothed altitude misses the fix by over 1 m")

    return _Flown(all_pos, all_vel, (lat0_deg, lon0_deg, alt0_msl), phase_first,
                  phase_speeds, patterns, v_sprint, R_turn_global)
