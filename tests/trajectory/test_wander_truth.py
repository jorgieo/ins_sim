"""The truth flown in wander axes: over the poles, and as the NED one away from them."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from ins_sim.config import default_trajectory_path
from ins_sim.core.earth_model import WGS84_OMEGA, horizontal_offset_n, normal_gravity
from ins_sim.core.wander import wander_matrix
from ins_sim.navigation.strapdown import NavState, strapdown_navgrade
from ins_sim.trajectory.kinematics import TruthTrajectory, build_trajectory
from ins_sim.trajectory.spline import NEDSplinePath

R_POLE = 6399593.6                                # the radius of curvature at a pole [m]


def _navigate(truth, **options):
    start = NavState(truth.L_b[0], truth.lambda_b[0], truth.h_b[0], truth.v_eb_n[0],
                     truth.C_b_n[0].as_quat())
    return strapdown_navgrade(truth.omega_ib_b, truth.f_ib_b, start, truth.tau_i, **options)


def _past_a_pole(pole, miss_m, tau_i=0.1, oversample=None):
    """20 km straight and level at 250 kt, passing `miss_m` from the pole halfway."""
    speed, h_b = 128.6, 3000.0
    lat = 90.0 - np.degrees(np.hypot(10e3, miss_m) / (R_POLE + h_b))
    aside = np.arctan2(miss_m, 10e3)
    v = speed * np.array([pole * np.cos(aside), np.sin(aside), 0.0])
    n = int(20e3 / speed / tau_i) * (oversample or 1) + 1
    return TruthTrajectory.from_wander_profile(np.tile(v, (n, 1)), tau_i, pole * lat, 20.0, h_b,
                                               oversample=oversample)


@pytest.mark.parametrize("oversample", [None, 5])
@pytest.mark.parametrize("miss_m", [0.0, 1000.0])
@pytest.mark.parametrize("pole", [1, -1])
def test_a_level_flight_past_a_pole_feels_nothing_odd(pole, miss_m, oversample):
    truth = _past_a_pole(pole, miss_m, oversample=oversample)
    closest = (np.pi / 2 - np.abs(truth.L_b)).min() * R_POLE
    assert closest == pytest.approx(miss_m, abs=10.0)
    # 1 g, apart from the Coriolis and centripetal accelerations, and no
    # rotation beyond the Earth's and the transport rate
    load = np.linalg.norm(truth.f_ib_b, axis=1) / truth.g
    assert np.abs(load - 1.0).max() < 5e-4
    limit = WGS84_OMEGA + 128.6 / 6.35e6
    assert np.linalg.norm(truth.omega_ib_b, axis=1).max() < limit
    assert np.degrees(np.abs(truth.euler_nb[:, :2])).max() < 1e-6
    assert all(np.all(np.isfinite(getattr(truth, name))) for name in (
        "r_lb_l", "v_eb_n", "v_eb_n_dot", "L_b", "lambda_b", "euler_nb", "psi_nw"))


def _turning(tau_i=0.1):
    """Ten minutes of turns and climbs, over the North Pole."""
    t = np.arange(int(600 / tau_i)) * tau_i
    heading = 0.4 * np.sin(t / 40.0)
    v = np.column_stack([128.0 * np.cos(heading), 128.0 * np.sin(heading), -3.0 * np.sin(t / 30.0)])
    return TruthTrajectory.from_wander_profile(v, tau_i, 89.7, 20.0, 3000.0)


@pytest.mark.parametrize("fly", [
    lambda: _past_a_pole(1, 0.0), lambda: _past_a_pole(-1, 0.0), lambda: _past_a_pole(1, 1000.0),
    _turning, lambda: TruthTrajectory.from_wander_profile(np.zeros((3600, 3)), 1.0, 90.0, 20.0),
    lambda: TruthTrajectory.from_wander_profile(np.tile([100.0, 30.0, 0.0], (600, 1)),
                                                1.0, -90.0, 20.0)],
    ids=["north", "south", "1 km off", "turning", "at rest", "from the pole"])
def test_a_perfect_imu_gives_no_error_in_wander_axes(fly):
    truth = fly()
    nav = _navigate(truth, nav_frame="wander")
    assert np.abs(nav.C_e_w - truth.C_e_w).max() * R_POLE < 1e-6
    assert np.abs(nav.h_b - truth.h_b).max() < 1e-7
    assert np.abs(nav.v_eb_w - truth.v_eb_w).max() < 1e-9
    assert (truth.C_b_w.inv() * Rot.from_quat(nav.q_b_w)).magnitude().max() < 1e-11
    # And the same state in NED, so an analysis can compare the two
    assert nav.lambda_b[0] == truth.lambda_b[0] == pytest.approx(np.radians(20.0), abs=1e-15)
    assert (truth.C_b_n[0].inv() * Rot.from_quat(nav.q_b_n[0])).magnitude() < 1e-12


def test_the_precision_navigator_follows_an_oversampled_truth_over_the_pole():
    truth = _past_a_pole(1, 0.0, oversample=5)
    nav = _navigate(truth, mechanization="precision", nav_frame="wander")
    assert np.abs(nav.C_e_w - truth.C_e_w).max() * R_POLE < 1e-5
    assert np.abs(nav.v_eb_w - truth.v_eb_w).max() < 1e-7


def test_the_bank_follows_the_turn_in_wander_axes():
    truth = _turning()
    turn_rate = np.gradient(np.arctan2(truth.v_eb_w[:, 1], truth.v_eb_w[:, 0]), 0.1)
    g = normal_gravity(np.radians(89.7), 3000.0)
    np.testing.assert_allclose(truth.euler_wb[:, 0], np.arctan(128.0 * turn_rate / g), atol=1e-6)
    np.testing.assert_array_equal(truth.euler_nb[:, 0], truth.euler_wb[:, 0])
    assert 5.0 < np.degrees(np.abs(truth.euler_nb[:, 0])).max() < 10.0


def test_the_states_agree_in_both_frames():
    truth = _turning()
    assert truth.nav_frame == "wander" and truth.psi_nw[0] == pytest.approx(0.0, abs=1e-12)
    np.testing.assert_allclose(wander_matrix(truth.L_b, truth.lambda_b, truth.psi_nw),
                               truth.C_e_w, atol=1e-14)
    to_ned = Rot.from_euler("z", truth.psi_nw[:, None])
    np.testing.assert_allclose(to_ned.apply(truth.v_eb_w), truth.v_eb_n, atol=1e-11)
    roll, pitch, heading = truth.euler_nb.T
    from_euler = Rot.from_euler("ZYX", np.column_stack([heading, pitch, roll]))
    assert (from_euler.inv() * truth.C_b_n).magnitude().max() < 1e-12


def test_a_given_attitude_is_flown():
    v = np.tile([50.0, 0.0, 0.0], (101, 1))
    euler = np.radians([5.0, 2.0, 30.0]) + np.linspace(0.0, 0.1, 101)[:, None]
    for oversample in (None, 10):
        truth = TruthTrajectory.from_wander_profile(v, 1.0, 90.0, 0.0, euler_wb=euler,
                                                    oversample=oversample)
        np.testing.assert_array_equal(truth.euler_wb, euler[::oversample or 1])
    # 105 rows and the velocity's 101 both make 10 whole intervals
    for rows, oversample in ((95, None), (95, 10), (105, 10)):
        with pytest.raises(ValueError, match="one row per row"):
            TruthTrajectory.from_wander_profile(v, 1.0, 90.0, 0.0, oversample=oversample,
                                                euler_wb=np.zeros((rows, 3)))


@pytest.mark.parametrize("oversample", [None, 1, 5])
def test_the_shortest_flight_is_one_imu_interval(oversample):
    needed = (oversample or 1) + 1
    v = np.tile([50.0, 0.0, 0.0], (needed, 1))
    truth = TruthTrajectory.from_wander_profile(v, 1.0, 90.0, 0.0, oversample=oversample)
    assert truth.omega_ib_b.shape == truth.f_ib_b.shape == (2, 3)
    assert np.linalg.norm(truth.f_ib_b[0]) == pytest.approx(truth.g[0], rel=1e-3)
    for rows in (0, needed - 1):
        with pytest.raises(ValueError, match=f"at least {needed} rows"):
            TruthTrajectory.from_wander_profile(v[:rows], 1.0, 90.0, 0.0, oversample=oversample)


# The first-order truth takes its position steps in its own frame, so the
# two part by a centimetre here; oversampled, by a micrometre.
@pytest.mark.parametrize("oversample, position_m", [(None, 0.02), (5, 1e-5)])
def test_a_spline_is_the_same_flight_in_both_frames(oversample, position_m):
    path = NEDSplinePath([[0.0, 0.0, 0.0], [20e3, 4e3, -100.0], [36e3, -8e3, -300.0]])
    ned, wander = (TruthTrajectory.from_spline(path, 100.0, 0.1, oversample=oversample,
                                               nav_frame=frame) for frame in ("ned", "wander"))
    assert ned.nav_frame == "ned" and ned.C_e_w is None
    np.testing.assert_allclose(wander.v_eb_n, ned.v_eb_n, atol=1e-11)
    # NED's r_lb_l scales longitude by the start's cos L_b; in w it is a distance
    north_east = horizontal_offset_n(ned.L_b, ned.lambda_b, ned.L_b[0], ned.lambda_b[0], ned.h_b[0])
    np.testing.assert_allclose(wander.r_lb_l[:, :2], np.transpose(north_east), atol=position_m)
    np.testing.assert_allclose(wander.r_lb_l[:, 2], ned.r_lb_l[:, 2], atol=position_m)
    np.testing.assert_allclose(wander.euler_nb[:, 1:], ned.euler_nb[:, 1:], atol=1e-11)
    # The bank leaves out the spin of the NED axes, 0.01 deg at this latitude
    assert np.degrees(np.abs(wander.euler_nb[:, 0] - ned.euler_nb[:, 0])).max() < 0.02
    np.testing.assert_allclose(wander.f_ib_b, ned.f_ib_b, atol=3e-3)
    if oversample is None:
        nav = _navigate(wander, nav_frame="wander")
        assert np.abs(nav.C_e_w - wander.C_e_w).max() * R_POLE < 1e-6


def test_the_packaged_mission_flies_the_same_track_in_wander_axes():
    # The mission builder steps positions in NED, so its waypoints are met there
    ned = build_trajectory(str(default_trajectory_path()), tau_i=1.0).truth
    wander = TruthTrajectory._in_wander_axes(
        ned.v_eb_n, None, 1.0, np.degrees(ned.L_b[0]), np.degrees(ned.lambda_b[0]), ned.h_b[0],
        None, from_ned=True)
    north = (wander.L_b - ned.L_b) * 6.36e6
    east = (wander.lambda_b - ned.lambda_b) * 6.38e6 * np.cos(ned.L_b)
    assert np.hypot(north, east).max() < 3.0                  # 1.8 m, and 0.18 m at 0.1 s
    np.testing.assert_allclose(wander.h_b, ned.h_b, atol=1e-9)


def test_bad_input_is_refused():
    path = NEDSplinePath([[0.0, 0.0, 0.0], [5e3, 0.0, 0.0]])
    with pytest.raises(ValueError, match="nav_frame: 'ecef'"):
        TruthTrajectory.from_spline(path, 100.0, 0.1, nav_frame="ecef")
    v = np.tile([50.0, 0.0, 0.0], (11, 1))
    for lat in (90.1, np.nan):
        with pytest.raises(ValueError, match="from -90 to 90"):
            TruthTrajectory.from_wander_profile(v, 1.0, lat)
    with pytest.raises(ValueError, match="positive integer"):
        TruthTrajectory.from_wander_profile(v, 1.0, 90.0, oversample=0)
