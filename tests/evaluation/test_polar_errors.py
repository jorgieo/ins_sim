"""Navigation errors measured at and across the poles, and as in NED away from them (#281)."""

from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from ins_sim.config.checks import read_mission_text
from ins_sim.core.earth_model import horizontal_offset_n, wgs84_radii
from ins_sim.core.wander import meridian_convergence, wander_matrix
from ins_sim.evaluation.errors import (attitude_errors, error_axes, position_error,
                                       position_errors, velocity_errors)
from ins_sim.evaluation.landing import approach_angles, landing_assessment
from ins_sim.evaluation.monte_carlo import run_monte_carlo
from ins_sim.sensors.imu import IMUSpec, draw_initial_misalignment
from ins_sim.trajectory.great_circle import follow_great_circle, great_circle
from ins_sim.trajectory.kinematics import build_trajectory_from_config

SPEC = IMUSpec(align_heading_std=1e-3, align_tilt_std=1e-4)
NO_ERRORS = IMUSpec(gyro_arw=0.0, gyro_bias_instability=0.0, gyro_br_std=0.0,
                    accel_vrw=0.0, accel_bias_instability=0.0, accel_br_std=0.0)


def _mission(lat, lon, heading, phases, dt=0.5, speed=450):
    cfg = read_mission_text(f"""format: 2
start: {{airborne: {{lat_deg: {lat}, lon_deg: {lon}, alt_ft: 10000, heading_deg: {heading}, speed_kt: {speed}}}}}
simulation_time: {{dt_s: {dt}}}
phases:
{phases}""", nav_frame="wander")
    return build_trajectory_from_config(cfg, nav_frame="wander").truth


def _leg(lat, lon):
    return f"  - {{type: waypoint, lat_deg: {lat}, lon_deg: {lon}, alt_ft: 10000, path: great_circle}}\n"


@pytest.fixture(scope="module")
def over_the_pole():
    truth = _mission(89.5, 20.0, 0.0, _leg(89.5, -160.0))
    return truth, run_monte_carlo(truth, SPEC, n_trials=3, seed=4)


@pytest.mark.parametrize("from_pole_m", [0.0, 1e-3, 1.0, 60.0, 5e3, 1e6])
@pytest.mark.parametrize("pole", [90.0, -90.0])
@pytest.mark.parametrize("course", [0.0, 35.0, 90.0, 200.0, 300.0])
def test_a_100_m_offset_is_reported_as_100_m_in_its_direction(from_pole_m, pole, course):
    lat = pole - np.sign(pole) * np.degrees(from_pole_m / wgs84_radii(np.pi / 2).R_N)
    est_L, est_lambda, _ = follow_great_circle(lat, 30.0, course, [100.0], 500.0)
    error = position_error(est_L, est_lambda, 497.0, np.radians(lat), np.radians(30.0), 500.0)[0]
    expected = 100.0 * np.cos(np.radians(course)), 100.0 * np.sin(np.radians(course)), 3.0
    np.testing.assert_allclose(error, expected, atol=1e-4)


# (lat1, lon1, lat2, lon2), then the heading at the start [deg] and the length
# [m] from GeographicLib 2.1. Many are almost opposite each other.
@pytest.mark.parametrize("points, heading_deg, distance_m", [
    ((90, 0, -80, 40), 140.000000000, 18887105.6012),
    ((90, 20, 89.5, -160), -0.000000000, 55846.9754),
    ((45, 0, -40, 150), 87.532955889, 17508414.8511),
    ((45, 0, -44.7, 179.6), 26.488976358, 19963356.2395),
    ((45, 0, -45, 179.9), 13.540434665, 20003008.4215),
    ((-30, 10, 29.9, -170.2), 161.890524736, 19989832.8276),
    ((0, 0, 0, 120), 90.000000000, 13358338.8952),
    ((0, 0, 0.2, 179.7), 21.552171431, 19975624.2770),
    ((-60, 170, 70, -20), 18.307429153, 18797817.5218),
    ((10, 0, -10.5, -179.5), -154.338276130, 19936456.7538),
])
def test_a_long_offset_agrees_with_geographiclib(points, heading_deg, distance_m):
    lat, lon, to_lat, to_lon = np.radians(points)
    north, east = horizontal_offset_n(to_lat, to_lon, lat, lon, 0.0)
    assert np.hypot(north, east) == pytest.approx(distance_m, abs=1e-3)
    off = np.degrees(np.arctan2(east, north)) - heading_deg
    assert (off + 180.0) % 360.0 - 180.0 == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize("lat, lon", [(90.0, 0.0), (45.0, 30.0), (0.0, 0.0), (-37.0, 100.0)])
def test_opposite_points_are_half_a_meridian_apart(lat, lon):
    # However it is reached, over either pole: twice the quarter meridian
    north, east = horizontal_offset_n(*np.radians([-lat, lon + 180.0, lat, lon]), 0.0)
    assert np.hypot(north, east) == pytest.approx(2.0 * 10001965.7293, abs=1e-3)


@pytest.mark.parametrize("lat, course", [(90.0, 0.0), (45.0, 0.0), (45.0, 60.0), (0.0, 30.0)])
@pytest.mark.parametrize("h_b", [0.0, 10e3])
def test_an_offset_grows_with_the_distance_flown(lat, course, h_b):
    # In steps of 50 km, to 19,000 km away
    flown = np.arange(0.0, 19.0e6, 50e3)
    L_b, lambda_b, _ = follow_great_circle(lat, 30.0, course, flown, h_b)
    north, east = horizontal_offset_n(L_b, lambda_b, np.radians(lat), np.radians(30.0), h_b)
    # At a height, the surface is taken as an ellipsoid, which is off by up to 0.1 m
    atol = 0.01 if h_b == 0.0 else 0.3
    np.testing.assert_allclose(north, flown * np.cos(np.radians(course)), atol=atol)
    np.testing.assert_allclose(east, flown * np.sin(np.radians(course)), atol=atol)


def test_a_whole_array_gives_the_same_as_one_point_at_a_time():
    # Some solved by iteration and some, almost opposite, by bisection
    rng = np.random.default_rng(3)
    lat, lon = rng.uniform(-1.5, 1.5, 20), rng.uniform(-3.0, 3.0, 20)
    to_lat = np.stack([-lat + 0.01, rng.uniform(-1.5, 1.5, 20)])
    to_lon = np.stack([lon + 3.13, rng.uniform(-3.0, 3.0, 20)])
    north, east = horizontal_offset_n(to_lat, to_lon, lat, lon, 500.0)
    assert north.shape == east.shape == (2, 20)
    for i, j in np.ndindex(2, 20):
        one = horizontal_offset_n(to_lat[i, j], to_lon[i, j], lat[j], lon[j], 500.0)
        np.testing.assert_allclose(one, (north[i, j], east[i, j]), atol=1e-5)


def test_no_offset_is_zero():
    for lat in (0.0, 0.7, np.pi / 2, -np.pi / 2):
        np.testing.assert_allclose(horizontal_offset_n(lat, 0.4, lat, 0.4, 100.0), 0.0, atol=1e-8)


def test_a_flight_past_the_equator_from_a_pole_ends_as_far_away_as_it_flew():
    # Heading 180 at the pole, so that it needs no turn to follow the start's meridian
    truth = _mission(90, 0.0, 180.0, "".join(_leg(lat, 0.0) for lat in (0, -80)), dt=10.0)
    away = np.hypot(truth.r_lb_l[:, 0], truth.r_lb_l[:, 1])
    speed = np.hypot(truth.v_eb_n[:, 0], truth.v_eb_n[:, 1])
    flown = np.sum(0.5 * (speed[1:] + speed[:-1])) * truth.tau_i
    assert flown > 18.8e6
    assert np.diff(away).min() > 0.0
    assert away[-1] == pytest.approx(flown, abs=1.0)


def test_an_offset_ignores_whole_turns_of_longitude():
    at = 0.3, 3.1, 0.3001, -3.1, 100.0
    np.testing.assert_allclose(horizontal_offset_n(0.3, 3.1 + 4 * np.pi, *at[2:]),
                               horizontal_offset_n(*at), atol=1e-6)


@pytest.mark.parametrize("lat", [0.0, 45.0, -60.0, 89.99, -89.99, 90.0])
def test_the_convergence_is_the_change_of_heading_along_a_geodesic(lat):
    for course in (10.0, 100.0, 250.0):
        L_b, lambda_b, psi = follow_great_circle(lat, 170.0, course, [20e3])
        turn = meridian_convergence(np.radians(lat), np.radians(170.0), L_b, lambda_b)
        off = np.degrees(turn - psi + np.radians(course))
        # The sphere's formula, on geodetic latitudes: 20 km turns it by 1e-6 deg or less
        assert np.abs((off + 180.0) % 360.0 - 180.0).max() < 1e-4


def test_nothing_jumps_across_a_pole(over_the_pole):
    truth, mc = over_the_pole
    assert np.pi / 2 - truth.L_b.max() < 1e-5              # within 60 m of it
    assert np.abs(np.diff(truth.lambda_b)).max() > 1.0     # where the longitude does
    speed = np.linalg.norm(truth.v_eb_n, axis=1).max()
    for track in (truth.r_lb_l, *mc.est_r_lb_l):
        assert np.linalg.norm(np.diff(track, axis=0), axis=1).max() < 1.01 * speed * truth.tau_i
    for errors, step in ((position_errors(truth, mc), 1.0), (velocity_errors(truth, mc), 0.01),
                         (mc.delta_psi_nb_n, 1e-5)):
        assert np.abs(errors).max() > 2.0 * step
        assert np.abs(np.diff(errors, axis=1)).max() < step


def test_a_track_over_the_pole_is_straight_and_as_long_as_flown(over_the_pole):
    truth, _ = over_the_pole
    north, east, _ = truth.r_lb_l[-1]
    assert north == pytest.approx(great_circle(89.5, 20.0, 89.5, -160.0, 3048.0)[1], abs=0.5)
    assert abs(east) < 0.01


@pytest.mark.parametrize("nav_frame", ["ned", "wander"])
def test_nothing_jumps_across_the_date_line(nav_frame):
    cfg = read_mission_text("""format: 2
start: {airborne: {lat_deg: 60, lon_deg: 179.8, alt_ft: 10000, heading_deg: 90, speed_kt: 450}}
simulation_time: {dt_s: 0.5}
phases:
  - {type: waypoint, lat_deg: 60, lon_deg: -179.8, alt_ft: 10000}
""")
    truth = build_trajectory_from_config(cfg, nav_frame=nav_frame).truth
    mc = run_monte_carlo(truth, SPEC, n_trials=2, seed=4)
    assert np.abs(np.diff(position_errors(truth, mc), axis=1)).max() < 1.0
    for track in (truth.r_lb_l, *mc.est_r_lb_l):
        assert np.linalg.norm(np.diff(track, axis=0), axis=1).max() < 130.0


@pytest.mark.parametrize("lat, heading", [(90, 40), (-90, 40), (90, 0)])
def test_a_perfect_imu_gives_no_error_from_a_pole(lat, heading):
    truth = _mission(lat, 30.0, heading, _leg(np.sign(lat) * 89.8, 75.0))
    mc = run_monte_carlo(truth, NO_ERRORS, n_trials=1)
    assert np.abs(position_errors(truth, mc)).max() < 1e-3
    assert np.abs(velocity_errors(truth, mc)).max() < 1e-6
    assert np.abs(mc.delta_psi_nb_n).max() < 1e-9


def test_the_first_attitude_error_is_the_alignment_draw_at_a_pole():
    truth = _mission(-90, 30.0, 40.0, _leg(-89.9, 75.0))
    mc = run_monte_carlo(truth, SPEC, n_trials=2, seed=7)
    for i, trial in enumerate(np.random.SeedSequence(7).spawn(2)):
        rng, _, _ = np.random.default_rng(trial).spawn(3)
        np.testing.assert_allclose(mc.delta_psi_nb_n[i, 0], draw_initial_misalignment(SPEC, rng),
                                   atol=1e-12)


@pytest.mark.parametrize("lat", [18.0, 89.99, 90.0])
def test_an_offset_alone_is_no_velocity_or_attitude_error(lat):
    # The estimate is 2 km away, on the same course and as level there.
    axes = np.radians(lat), 0.3, 0.7
    C_b_w = Rot.from_euler("ZYX", [[0.4, 0.1, -0.2]])
    v_w = np.array([[90.0, 40.0, -3.0]])
    truth = SimpleNamespace(nav_frame="wander", L_b=np.array([axes[0]]), lambda_b=np.array([0.3]),
                            psi_nw=np.array([0.7]), C_b_w=C_b_w, v_eb_w=v_w,
                            C_e_w=wander_matrix(*axes)[None], h_b=np.zeros(1))
    est_L, est_lambda, psi = follow_great_circle(lat, np.degrees(0.3), 100.0, [2e3])
    turn = Rot.from_euler("z", [[0.7 + psi[0] - np.radians(100.0)]])     # its North from w
    mc = SimpleNamespace(est_L_b=est_L, est_lambda_b=est_lambda, est_v_eb_n=turn.apply(v_w))
    np.testing.assert_allclose(velocity_errors(truth, mc), 0.0, atol=1e-4)
    np.testing.assert_allclose(attitude_errors(truth, turn * C_b_w, est_L, est_lambda), 0.0,
                               atol=1e-6)


def test_both_frames_measure_the_same_errors_away_from_the_poles():
    cfg = read_mission_text("""format: 2
start: {airborne: {lat_deg: 18, lon_deg: 0, alt_ft: 10000, heading_deg: 70, speed_kt: 450}}
simulation_time: {dt_s: 0.2}
phases:
  - {type: waypoint, lat_deg: 18.8, lon_deg: 1, alt_ft: 10000}
""")
    size = {}
    for frame in ("ned", "wander"):
        truth = build_trajectory_from_config(cfg, nav_frame=frame).truth
        mc = run_monte_carlo(truth, SPEC, n_trials=3, seed=2)
        size[frame] = [np.linalg.norm(e[..., :2], axis=-1) for e in (
            position_errors(truth, mc), velocity_errors(truth, mc), mc.delta_psi_nb_n)]
    for ned, wander, atol in zip(size["ned"], size["wander"], (0.5, 0.01, 1e-6)):
        assert ned.max() > 20 * atol
        np.testing.assert_allclose(wander, ned, atol=atol)


def test_the_axes_are_named_after_the_truths_frame(over_the_pole):
    assert error_axes(over_the_pole[0]) == ("x", "y", "Down")
    assert error_axes(SimpleNamespace(nav_frame="ned")) == ("North", "East", "Down")


def test_worker_processes_run_trials_over_a_pole(over_the_pole):
    truth, serial = over_the_pole
    parallel = run_monte_carlo(truth, SPEC, n_trials=3, seed=4, n_workers=2)
    for name, values in serial._asdict().items():
        np.testing.assert_array_equal(getattr(parallel, name), values, err_msg=name)


def test_a_landing_at_the_south_pole_is_judged_along_its_own_final():
    truth = _mission(-89.7, 60.0, 180.0, "  - {type: landing, runway: {airport: NZSP, runway: 20T}, "
                     "approach: {speed_kt: 140}, touchdown: {speed_kt: 125}}\n", dt=0.1, speed=200)
    gate, = truth.landings
    k = int(round(gate.t / truth.tau_i))
    # North turns by over 40 deg between the gate and the runway, 20T being at 278.6 deg
    heading = truth.euler_nb[k, 2] % (2 * np.pi)
    assert gate.heading == pytest.approx(heading, abs=2e-3)
    assert abs(np.degrees(gate.heading) - 278.6) > 40.0

    # A trial believing it is 20 m further along the final, and one 20 m to its right
    est = [follow_great_circle(np.degrees(truth.L_b[j]), np.degrees(truth.lambda_b[j]),
                               np.degrees(truth.euler_nb[j, 2]) + side, [20.0], truth.h_b[j])
           for side in (0.0, 90.0) for j in range(len(truth.t)) if abs(j - k) < 3]
    n = len(est) // 2
    mc = SimpleNamespace(est_h_b=np.tile(truth.h_b, (2, 1)), est_L_b=np.tile(truth.L_b, (2, 1)),
                         est_lambda_b=np.tile(truth.lambda_b, (2, 1)))
    for trial in range(2):
        mc.est_L_b[trial, k - 2:k + 3] = [e[0][0] for e in est[trial * n:(trial + 1) * n]]
        mc.est_lambda_b[trial, k - 2:k + 3] = [e[1][0] for e in est[trial * n:(trial + 1) * n]]
    landing, = landing_assessment(truth, mc)
    along, side = (np.array([np.cos(gate.heading + a), np.sin(gate.heading + a), 0.0]) * 20.0
                   for a in (0.0, np.pi / 2))
    azimuth, elevation = approach_angles(gate, [along, side])
    np.testing.assert_allclose(landing.azimuth, azimuth, atol=1e-4)
    np.testing.assert_allclose(landing.elevation, elevation, atol=1e-6)
    assert abs(landing.azimuth[0]) < 1e-4 and landing.azimuth[1] < -0.015
