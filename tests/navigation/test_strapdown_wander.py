"""The navigator in wander axes: as the NED one away from the poles, and sound at them."""

import copy
import pickle

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from ins_sim.config import default_trajectory_path
from ins_sim.core.earth_model import horizontal_offset_n, normal_gravity
from ins_sim.core.wander import (advance_wander_matrix, earth_rate_w, transport_rate_w,
                                 wander_matrix)
from ins_sim.navigation.strapdown import (NavSolution, NavState, WanderNavSolution,
                                          strapdown_navgrade)
from ins_sim.trajectory.kinematics import build_trajectory

MECHANIZATIONS = ["basic", "precision"]
POLES = [np.pi / 2, -np.pi / 2]


@pytest.fixture(scope="module")
def truth():
    return build_trajectory(str(default_trajectory_path()), tau_i=1.0, oversample=10)[0]


def _navigate(truth, **options):
    start = NavState(truth.L_b[0], truth.lambda_b[0], truth.h_b[0], truth.v_eb_n[0],
                     truth.C_b_n[0].as_quat())
    return strapdown_navgrade(truth.omega_ib_b, truth.f_ib_b, start, truth.tau_i, **options)


# The basic update is first order, so the frames' own integration errors differ:
# by 1.3 m at 0.1 s steps, and ten times that here. The precision update is
# second order: 0.3 mm at 0.1 s, and a hundred times that here.
@pytest.mark.parametrize("mechanization, position_m, velocity, attitude_deg", [
    ("basic", 15.0, 0.02, 2e-4), ("precision", 0.05, 6e-5, 1.2e-5)])
def test_both_frames_agree_on_the_packaged_mission(truth, mechanization, position_m, velocity,
                                                   attitude_deg):
    ned, wander = (_navigate(truth, meas_h_b=truth.h_b, mechanization=mechanization, nav_frame=f)
                   for f in ("ned", "wander"))
    north = (wander.L_b - ned.L_b) * 6.36e6
    east = (wander.lambda_b - ned.lambda_b) * 6.38e6 * np.cos(ned.L_b)
    assert np.hypot(north, east).max() < position_m
    assert np.abs(wander.h_b - ned.h_b).max() < position_m / 1000.0
    assert np.abs(wander.v_eb_n - ned.v_eb_n).max() < velocity
    turn = Rot.from_quat(wander.q_b_n) * Rot.from_quat(ned.q_b_n).inv()
    assert np.degrees(turn.magnitude()).max() < attitude_deg
    # NED's r_lb_l scales longitude by the start's cos L_b; in w it is a distance
    north_east = horizontal_offset_n(ned.L_b, ned.lambda_b, ned.L_b[0], ned.lambda_b[0], ned.h_b[0])
    np.testing.assert_allclose(wander.r_lb_l[:, :2], np.transpose(north_east), atol=position_m)
    np.testing.assert_allclose(wander.r_lb_l[:, 2], ned.r_lb_l[:, 2], atol=position_m)


def test_the_vertical_channel_runs_free_as_in_ned(truth):
    ned, wander = (_navigate(truth, mechanization="precision", nav_frame=f)
                   for f in ("ned", "wander"))
    drift = np.abs(ned.h_b - truth.h_b).max()
    assert drift > 100.0
    assert np.abs(wander.h_b - ned.h_b).max() < 1e-3 * drift


def test_the_solution_holds_the_same_state_in_both_frames(truth):
    nav = _navigate(truth, nav_frame="wander")
    assert isinstance(nav, WanderNavSolution) and isinstance(nav, NavSolution)
    r_lb_l, L_b, lambda_b, h_b, v_eb_n, q_b_n = nav                 # unpacks as before
    assert nav.psi_nw[0] == pytest.approx(0.0, abs=1e-15) and np.abs(nav.psi_nw).max() > 1e-3
    np.testing.assert_allclose(wander_matrix(L_b, lambda_b, nav.psi_nw), nav.C_e_w, atol=1e-14)
    to_ned = Rot.from_euler("z", nav.psi_nw[:, None])
    np.testing.assert_allclose(to_ned.apply(nav.v_eb_w), v_eb_n, atol=1e-11)
    turn = (to_ned * Rot.from_quat(nav.q_b_w)).inv() * Rot.from_quat(q_b_n)
    assert turn.magnitude().max() < 1e-14


def test_a_copy_keeps_the_wander_states(truth):
    nav = _navigate(truth, nav_frame="wander")
    for other in (nav._replace(h_b=nav.h_b + 1.0), copy.deepcopy(nav),
                  pickle.loads(pickle.dumps(nav))):
        assert type(other) is WanderNavSolution and len(other) == 6
        for name in ("C_e_w", "v_eb_w", "q_b_w", "psi_nw"):
            np.testing.assert_array_equal(getattr(other, name), getattr(nav, name))
    assert nav._replace(h_b=0.0, psi_nw=1.0).psi_nw == 1.0
    np.testing.assert_array_equal(nav._replace(h_b=nav.h_b + 1.0).h_b, nav.h_b + 1.0)


def test_ned_is_the_default_and_returns_a_plain_solution(truth):
    assert type(_navigate(truth)) is NavSolution
    for a, b in zip(_navigate(truth), _navigate(truth, nav_frame="ned")):
        np.testing.assert_array_equal(a, b)
    with pytest.raises(ValueError, match="nav_frame: 'ecef'"):
        _navigate(truth, nav_frame="ecef")


def _straight(C_e_w, v_eb_w, h_b, tau_i, n):
    """A perfect level IMU flying straight in wander axes, and where it goes.

    Its axes stay on the frame's, so it senses the frame's rotation, and
    gravity and the Coriolis acceleration.
    """
    gyro, accel, where = [], [], []
    for _ in range(n):
        omega_ie_w, omega_ew_w = earth_rate_w(C_e_w), transport_rate_w(v_eb_w, C_e_w, h_b)
        g = normal_gravity(np.arcsin(np.clip(-C_e_w[2, 2], -1.0, 1.0)), h_b)
        gyro.append(omega_ie_w + omega_ew_w)
        accel.append(np.cross(2.0 * omega_ie_w + omega_ew_w, v_eb_w) - [0.0, 0.0, g])
        where.append(C_e_w)
        C_e_w = advance_wander_matrix(C_e_w, omega_ew_w * tau_i)
    return np.array(gyro), np.array(accel), np.array(where)


@pytest.mark.parametrize("mechanization", MECHANIZATIONS)
@pytest.mark.parametrize("pole", POLES)
def test_an_aircraft_at_rest_at_a_pole_stays_at_rest(pole, mechanization):
    # An hour at rest, with the start's longitude as arbitrary as it is there
    gyro, accel, _ = _straight(wander_matrix(pole, 0.0, 0.0), np.zeros(3), 100.0, 1.0, 3600)
    start = NavState(pole, 1.0, 100.0, np.zeros(3), [0.0, 0.0, 0.0, 1.0])
    nav = strapdown_navgrade(gyro, accel, start, 1.0, meas_h_b=np.full(3600, 100.0),
                             mechanization=mechanization, nav_frame="wander")
    assert all(np.all(np.isfinite(x)) for x in nav)
    assert nav.lambda_b[0] == 1.0 and nav.psi_nw[0] == pytest.approx(0.0, abs=1e-15)
    assert np.abs(nav.v_eb_w).max() < 1e-9
    assert np.abs(nav.h_b - 100.0).max() < 1e-9
    assert np.hypot(nav.C_e_w[:, 2, 0], nav.C_e_w[:, 2, 1]).max() * 6.4e6 < 1e-6   # metres
    assert Rot.from_quat(nav.q_b_w).magnitude().max() < 1e-12


@pytest.mark.parametrize("mechanization", MECHANIZATIONS)
@pytest.mark.parametrize("pole", POLES)
def test_a_straight_flight_crosses_a_pole(pole, mechanization):
    # From 10 km before the pole to 10 km past it, at 250 kt and 3000 m
    speed, h_b, tau_i, longitude = 128.6, 3000.0, 0.1, 0.4
    towards = np.sign(pole)
    R = 6399593.6 + h_b                      # the radius of curvature at a pole
    L_b0 = pole - towards * 10e3 / R
    v = np.array([towards * speed, 0.0, 0.0])
    n = int(20e3 / (speed * tau_i)) + 1
    gyro, accel, where = _straight(wander_matrix(L_b0, longitude, 0.0), v, h_b, tau_i, n)
    start = NavState(L_b0, longitude, h_b, v, [0.0, 0.0, 0.0, 1.0])
    nav = strapdown_navgrade(gyro, accel, start, tau_i, meas_h_b=np.full(n, h_b),
                             mechanization=mechanization, nav_frame="wander")

    assert all(np.all(np.isfinite(x)) for x in nav)
    assert np.abs(nav.C_e_w - where).max() * R < 1e-3
    # The precision update expects an integrating IMU, and gets samples here
    np.testing.assert_allclose(nav.v_eb_w, np.tile(v, (n, 1)), rtol=0,
                               atol=1e-6 if mechanization == "basic" else 2e-5)
    assert Rot.from_quat(nav.q_b_w).magnitude().max() < (
        1e-9 if mechanization == "basic" else 2e-8)
    # It comes out on the opposite meridian, now flying away from the pole
    to_pole = (pole - nav.L_b[-1]) * towards * R
    assert to_pole == pytest.approx((n - 1) * speed * tau_i - 10e3, abs=0.1)
    assert to_pole > 9.9e3
    across = (nav.lambda_b[-1] - longitude + 0.5 * np.pi) % (2.0 * np.pi) - 0.5 * np.pi
    assert across == pytest.approx(np.pi, abs=1e-6)
    assert nav.v_eb_n[-1, 0] == pytest.approx(-towards * speed, abs=1e-3)
