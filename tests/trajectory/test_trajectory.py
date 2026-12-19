import os
from pathlib import Path

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation as Rot

from ins_sim.config.checks import ConfigError
from ins_sim.trajectory.spline import NEDSplinePath
from ins_sim.trajectory.kinematics import (
    TruthTrajectory, build_trajectory, _euler_from_velocity,
    _ground_roll, _meridian_arc, _rhumb_line, _advance_geodetic,
    _straight, _climb, _turn, _loiter, _join,
)

FIXTURE_YAML = os.path.join(os.path.dirname(__file__), "..", "fixtures", "tiny_phases.yaml")


# =========================================================================
# NEDSplinePath
# =========================================================================
def test_spline_hits_waypoints_at_their_arc_length_knots():
    waypoints = np.array([
        [0.0, 0.0, 0.0],
        [100.0, 0.0, 0.0],
        [100.0, 100.0, -10.0],
    ])
    path = NEDSplinePath(waypoints)
    for s_knot, wp in zip(path.s_knots, waypoints):
        np.testing.assert_allclose(path.position(s_knot), wp, atol=1e-9)


def test_spline_length_matches_sum_of_chord_segments():
    waypoints = np.array([
        [0.0, 0.0, 0.0],
        [3.0, 4.0, 0.0],      # chord length 5
        [3.0, 4.0, -12.0],    # chord length 12
    ])
    path = NEDSplinePath(waypoints)
    assert path.length == pytest.approx(17.0)


def test_spline_clips_out_of_range_arc_length():
    waypoints = np.array([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]])
    path = NEDSplinePath(waypoints)
    np.testing.assert_allclose(path.position(-5.0), path.position(0.0))
    np.testing.assert_allclose(path.position(path.length + 5.0), path.position(path.length))


# =========================================================================
# TruthTrajectory
# =========================================================================
def test_truth_trajectory_straight_line_heading_and_quaternion_convention():
    # Straight line due east: heading should be constant ~90 deg, and at
    # zero bank/pitch the body->NED rotation should be (near) identity, so
    # quat ~= [0, 0, 0, 1] -- scalar-last [x, y, z, w] convention.
    waypoints = [[0.0, 0.0, 0.0], [0.0, 5000.0, 0.0]]
    path = NEDSplinePath(waypoints)
    truth = TruthTrajectory.from_spline(path, speed=100.0, tau_i=0.1)

    interior = slice(20, -20)   # avoid spline-endpoint derivative artifacts
    heading_deg = np.rad2deg(truth.euler_nb[interior, 2])
    np.testing.assert_allclose(heading_deg, 90.0, atol=0.5)

    quat = truth.C_b_n.as_quat()
    assert quat.shape == (len(truth.t), 4)
    # scalar-last: the w (last) component should be near cos(0/2)=1 for this
    # near-level, near-zero-heading-rate... but heading=90 deg here, so check
    # against an explicit Rotation built the same way instead.
    expected = Rot.from_euler('ZYX', np.column_stack([
        truth.euler_nb[interior, 2], truth.euler_nb[interior, 1], truth.euler_nb[interior, 0],
    ])).as_quat()
    np.testing.assert_allclose(quat[interior], expected, atol=1e-9)


def test_truth_trajectory_level_zero_heading_quat_is_near_identity():
    # heading=0 (due north), no turn, no climb -> phi=theta=psi~0 -> quat ~= [0,0,0,1].
    waypoints = [[0.0, 0.0, 0.0], [5000.0, 0.0, 0.0]]
    path = NEDSplinePath(waypoints)
    truth = TruthTrajectory.from_spline(path, speed=100.0, tau_i=0.1)
    mid = len(truth.t) // 2
    quat_mid = truth.C_b_n[mid].as_quat()
    np.testing.assert_allclose(quat_mid, [0.0, 0.0, 0.0, 1.0], atol=1e-6)


def test_truth_trajectory_rotations_are_orthonormal():
    waypoints = [[0.0, 0.0, 0.0], [1000.0, 500.0, -50.0], [3000.0, 1500.0, -100.0]]
    path = NEDSplinePath(waypoints)
    truth = TruthTrajectory.from_spline(path, speed=80.0, tau_i=0.1)
    R = truth.C_b_n.as_matrix()
    should_be_identity = np.einsum('kij,kil->kjl', R, R)
    eye = np.tile(np.eye(3), (len(truth.t), 1, 1))
    np.testing.assert_allclose(should_be_identity, eye, atol=1e-9)
    dets = np.linalg.det(R)
    np.testing.assert_allclose(dets, 1.0, atol=1e-9)


# =========================================================================
# build_trajectory (YAML-driven)
# =========================================================================
def test_build_trajectory_fixture_yaml_has_expected_attributes_and_shape():
    truth, v_sprint, R_turn = build_trajectory(FIXTURE_YAML)

    expected_attrs = {"t", "tau_i", "r_lb_l", "v_eb_n", "v_eb_n_dot", "L_b",
                      "lambda_b", "h_b", "euler_nb", "C_b_n", "omega_ib_b",
                      "f_ib_b", "g"}
    assert expected_attrs.issubset(set(dir(truth)))

    M = len(truth.t)
    assert M > 1
    assert truth.r_lb_l.shape == (M, 3)
    assert truth.omega_ib_b.shape == (M, 3)
    assert truth.f_ib_b.shape == (M, 3)
    assert np.all(np.diff(truth.t) > 0)
    np.testing.assert_allclose(truth.r_lb_l[0], [0.0, 0.0, 0.0], atol=1e-6)
    assert np.all(np.isfinite(truth.r_lb_l))
    assert np.all(np.isfinite(truth.omega_ib_b))
    assert np.all(np.isfinite(truth.f_ib_b))


def test_build_trajectory_overrides_dt():
    truth, *_ = build_trajectory(FIXTURE_YAML, tau_i=0.25)
    assert truth.tau_i == 0.25


def test_oversampled_truth_keeps_the_imu_interval_and_whole_intervals():
    truth, *_ = build_trajectory(FIXTURE_YAML, tau_i=0.5, oversample=5)
    fine, *_ = build_trajectory(FIXTURE_YAML, tau_i=0.1)
    assert truth.tau_i == 0.5 and truth.oversample == 5
    np.testing.assert_allclose(np.diff(truth.t), 0.5)
    assert len(truth.t) == (len(fine.t) - 1) // 5 + 1
    for name in ("r_lb_l", "v_eb_n", "omega_ib_b", "f_ib_b", "euler_nb"):
        assert getattr(truth, name).shape[0] == len(truth.t)
    # The states are the fine profile's, every fifth sample.
    np.testing.assert_array_equal(truth.v_eb_n, fine.v_eb_n[::5][:len(truth.t)])


def test_oversampled_outputs_are_interval_averages_for_steady_flight():
    """In straight, level, unaccelerated flight the rates barely change, so
    the averaged outputs equal the instantaneous ones (the transport rate
    drifts by about 1e-9 rad/s per second as the latitude changes)."""
    path = NEDSplinePath([[0.0, 0.0, -1000.0], [10000.0, 0.0, -1000.0]])
    exact = TruthTrajectory.from_spline(path, speed=200.0, tau_i=0.5)
    averaged = TruthTrajectory.from_spline(path, speed=200.0, tau_i=0.5, oversample=10)
    n = min(len(exact.t), len(averaged.t)) - 2
    np.testing.assert_allclose(averaged.f_ib_b[1:n], exact.f_ib_b[1:n], atol=1e-6)
    np.testing.assert_allclose(averaged.omega_ib_b[1:n], exact.omega_ib_b[1:n], atol=1e-9)


def test_oversampled_spline_keeps_its_speed_to_the_end():
    """A path that ends part-way through a profile step must not end with a
    reversed velocity (and a large false specific-force pulse)."""
    path = NEDSplinePath([[0.0, 0.0, 0.0], [4991.0, 0.0, 0.0]])
    truth = TruthTrajectory.from_spline(path, speed=100.0, tau_i=1.0, oversample=10)
    np.testing.assert_allclose(truth.v_eb_n[-3:, 0], 100.0, atol=1e-6)
    np.testing.assert_allclose(truth.f_ib_b[-3:, 0], 0.0, atol=1e-6)


def test_gamma_is_the_mean_rotation_over_the_interval():
    from ins_sim.trajectory.kinematics import _gamma_apply
    psi = np.array([[0.3, -0.2, 0.5], [1e-6, 0.0, 2e-6]])
    x = np.array([[1.0, 2.0, 3.0], [0.5, -1.0, 2.0]])
    s = (np.arange(4000) + 0.5) / 4000                 # midpoint rule over [0, 1]
    for p, v in zip(psi, x):
        mean = Rot.from_rotvec(s[:, None] * p).apply(v).mean(axis=0)
        np.testing.assert_allclose(_gamma_apply(p[None], v[None])[0], mean, atol=1e-7)


FT = 0.3048
KT = 0.514444


def _mission(tmp_path, phases):
    """Writes a mission YAML that departs like the fixture and flies `phases`."""
    with open(FIXTURE_YAML) as fh:
        cfg = yaml.safe_load(fh)
    cfg["phases"] = phases
    path = tmp_path / "mission.yaml"
    path.write_text(yaml.safe_dump(cfg))
    return str(path)


ROLL_AND_TAKEOFF = [          # on the fixture's runway, heading 90°
    {"type": "ground_roll", "run_length_m": 200.0, "speed_final_kt": 100.0},
    {"type": "takeoff", "pitch_deg": 5.0, "speed_kt": 120.0, "duration_s": 5.0},
    {"type": "climb", "pitch_deg": 8.0, "speed_kt": 150.0,
     "to_altitude_ft": 3000.0},
]


def test_waypoint_leg_descends_to_the_waypoint_altitude(tmp_path):
    path = _mission(tmp_path, ROLL_AND_TAKEOFF + [
        {"type": "waypoint", "lat_deg": 18.50, "lon_deg": -66.95,
         "alt_ft": 1000.0, "speed_kt": 150.0}])
    truth, *_ = build_trajectory(path, tau_i=0.5)
    assert truth.h_b.max() == pytest.approx(3000.0 * FT, abs=20.0)
    assert truth.h_b[-1] == pytest.approx(1000.0 * FT, abs=20.0)
    assert np.all(truth.v_eb_n[-50:, 2] > 0.0)      # still descending at the end


@pytest.mark.parametrize("pitch_deg", [5.0, -5.0])
def test_climb_phase_descends_to_a_lower_target(tmp_path, pitch_deg):
    path = _mission(tmp_path, ROLL_AND_TAKEOFF + [
        {"type": "climb", "pitch_deg": pitch_deg, "speed_kt": 150.0,
         "to_altitude_ft": 1500.0}])
    truth, *_ = build_trajectory(path, tau_i=0.5)
    assert truth.h_b[-1] == pytest.approx(1500.0 * FT, abs=20.0)


def test_first_phase_must_be_a_ground_roll(tmp_path):
    path = _mission(tmp_path, ROLL_AND_TAKEOFF[1:])
    with pytest.raises(ValueError, match="first phase must be a 'ground_roll'"):
        build_trajectory(path, tau_i=0.5)


def test_only_the_first_phase_can_be_a_ground_roll(tmp_path):
    path = _mission(tmp_path, ROLL_AND_TAKEOFF + ROLL_AND_TAKEOFF[:1])
    with pytest.raises(ValueError, match="only the first phase"):
        build_trajectory(path, tau_i=0.5)


def test_mach_speed_ramp_needs_an_altitude(tmp_path):
    path = _mission(tmp_path, ROLL_AND_TAKEOFF[:2] + [
        {"type": "speed_ramp", "speed_end_mach": 0.3, "duration_s": 10.0}])
    with pytest.raises(ValueError, match="speed_end_mach needs an earlier"):
        build_trajectory(path, tau_i=0.5)


# =========================================================================
# Maneuver helpers
# =========================================================================
def test_ground_roll_reaches_target_speed_and_distance():
    pos, vel = _ground_roll(hdg_deg=0.0, v_final=50.0, run_len=500.0, dt=0.05)
    assert vel[-1, 0] == pytest.approx(50.0, rel=1e-2)
    assert pos[-1, 0] == pytest.approx(500.0, rel=1e-2)
    np.testing.assert_allclose(pos[:, 1], 0.0)


def test_meridian_arc_equator_to_pole():
    # The WGS84 meridian quadrant, 10 001 965.729 m.
    assert _meridian_arc(np.pi / 2) == pytest.approx(10_001_965.729, abs=1e-3)


def test_rhumb_line_along_a_meridian_and_the_equator():
    heading, dist = _rhumb_line(0.0, 0.0, 1.0, 0.0)
    assert heading == pytest.approx(0.0, abs=1e-9)
    assert dist == pytest.approx(110_574.389, abs=1e-3)    # 1 deg of meridian
    heading, dist = _rhumb_line(0.0, 0.0, 0.0, 1.0)
    assert heading == pytest.approx(90.0, abs=1e-9)
    assert dist == pytest.approx(111_319.491, abs=1e-3)    # 1 deg of equator


def test_rhumb_line_matches_geographiclib():
    # GeographicLib's Rhumb.Inverse example, JFK to LHR.
    heading, dist = _rhumb_line(40.6, -73.8, 51.6, -0.5)
    assert heading == pytest.approx(77.768389710255676, abs=1e-9)
    assert dist == pytest.approx(5_771_083.38332803, abs=1e-3)


def test_rhumb_line_crosses_the_antimeridian_the_short_way():
    heading, dist = _rhumb_line(10.0, 170.0, 10.0, -170.0)
    assert heading == pytest.approx(90.0, abs=1e-9)
    assert dist < 2.5e6


@pytest.mark.parametrize("d_lat", [1e-11, 1e-9, 1e-7, 5.7e-5, 5.8e-5])
def test_rhumb_line_length_is_smooth_near_a_parallel(d_lat):
    # Nearly along a parallel, the meridian-arc and isometric-latitude
    # differences cancel; the length must still change smoothly.
    _, along = _rhumb_line(18.5, -67.0, 18.5, -66.0, h_b=1500.0)
    _, nearly = _rhumb_line(18.5, -67.0, 18.5 + d_lat, -66.0, h_b=1500.0)
    assert nearly == pytest.approx(along, abs=0.03)


@pytest.mark.parametrize("end", [(18.85, -66.80), (17.00, -66.50), (18.4949, -66.0)])
def test_flying_the_rhumb_line_ends_on_the_fix(end):
    # The truth's own integration, at the leg's heading and distance and
    # at height, lands on the fix.
    start, h_b, speed, dt = (18.4949, -67.1294), 4572.0, 130.0, 0.01
    heading, dist = _rhumb_line(*start, *end, h_b=h_b)
    n = int(round(dist / (speed * dt)))
    v = speed * dist / (n * speed * dt)                    # end on a whole step
    psi = np.radians(heading)
    vel = np.tile([v * np.cos(psi), v * np.sin(psi), 0.0], (n + 1, 1))
    L, lam, _ = _advance_geodetic((np.radians(start[0]), np.radians(start[1]), h_b), vel, dt)
    assert np.degrees(L) == pytest.approx(end[0], abs=1e-6)        # about 0.1 m
    assert np.degrees(lam) == pytest.approx(end[1], abs=1e-6)


MISSIONS_WITH_WAYPOINTS = [
    Path(__file__).resolve().parents[2] / "ins_sim" / "config" / "bqn_departure.yaml",
    Path(__file__).resolve().parents[2] / "docs" / "examples" / "missions" / "training_flight.yaml",
]


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
@pytest.mark.parametrize("path", MISSIONS_WITH_WAYPOINTS, ids=lambda p: p.name)
def test_missions_reach_their_waypoints(path, tau_i):
    # Legs are aimed from the turn exit along the rhumb line, and every
    # phase ends on a whole step, so the truth passes over each fix at its
    # altitude. It missed them by kilometres when legs were measured from
    # the turn start on a flat Earth.
    truth = build_trajectory(str(path), tau_i=tau_i).truth
    _check_waypoints(path, truth)
    assert np.max(np.abs(truth.v_eb_n_dot[:, 2])) < 0.5 * 9.81


def _check_waypoints(path, truth):
    from ins_sim.core.earth_model import wgs84_radii
    phases = yaml.safe_load(path.read_text(encoding="utf-8"))["phases"]
    for phase in phases:
        if phase["type"] != "waypoint":
            continue
        L, lam = np.radians(phase["lat_deg"]), np.radians(phase["lon_deg"])
        R_N, R_E = wgs84_radii(L)
        north = (truth.L_b - L) * (R_N + truth.h_b)
        east = (truth.lambda_b - lam) * (R_E + truth.h_b) * np.cos(L)
        miss = np.hypot(north, east)
        # Check the first arrival, not a closer pass after a loiter.
        near = np.flatnonzero(miss < 10.0)
        assert near.size, phase
        k = near[0]
        while k + 1 < len(miss) and miss[k + 1] < miss[k]:
            k += 1
        assert miss[k] < 10.0, phase
        assert truth.h_b[k] == pytest.approx(phase["alt_ft"] * 0.3048, abs=1.0), phase


@pytest.mark.parametrize("dist", [100.0, 1234.5, 98765.4])
def test_a_straight_ends_on_its_distance(dist):
    pos, vel = _straight(np.zeros(3), 30.0, dist, speed=130.0, dt=0.1)
    assert np.hypot(*pos[-1, :2]) == pytest.approx(dist, abs=1e-9)
    steps = len(pos) - 1                    # the speed changes by at most 1/(2n)
    assert abs(np.hypot(*vel[0, :2]) / 130.0 - 1.0) <= 0.5 / steps


@pytest.mark.parametrize("dt", [0.1, 1.0])
def test_a_climb_ends_on_its_altitude(dt):
    pos, _ = _climb(np.zeros(3), 80.0, 128.6, 0.0, -4500.0, pitch_deg=10.0, dt=dt)
    assert pos[-1, 2] == pytest.approx(-4500.0, abs=1e-9)


@pytest.mark.parametrize("dt", [0.1, 1.0])
def test_a_turn_ends_on_its_heading(dt):
    _, vel, exit_hdg = _turn(np.zeros(3), 10.0, 137.3, 128.6, 0.0, 3600.0, dt)
    assert exit_hdg == pytest.approx(137.3, abs=1e-9)
    assert np.degrees(np.arctan2(vel[-1, 1], vel[-1, 0])) == pytest.approx(137.3, abs=1e-9)


def test_a_join_gives_the_shared_sample_the_next_velocity():
    # The truth steps from a sample with that sample's velocity, so the
    # step after a climb must be level, not one more step of climb.
    climb = (np.array([[0.0, 0, 0], [1, 0, -1]]), np.array([[1.0, 0, -1], [1, 0, -1]]))
    level = (np.array([[1.0, 0, -1], [2, 0, -1]]), np.array([[1.0, 0, 0], [1, 0, 0]]))
    one_sample = (np.array([[2.0, 0, -1]]), np.zeros((1, 3)))
    pos, vel = _join([climb, level, one_sample])
    np.testing.assert_array_equal(pos, [[0, 0, 0], [1, 0, -1], [2, 0, -1]])
    np.testing.assert_array_equal(vel, [[1, 0, -1], [1, 0, 0], [1, 0, 0]])


@pytest.mark.parametrize("dt", [0.1, 1.0])
def test_a_loiter_closes_its_circles(dt):
    pos, vel = _loiter(np.array([5.0, 7.0, -900.0]), 40.0, 128.6, -900.0, 2, 3000.0, dt=dt)
    np.testing.assert_allclose(pos[-1], pos[0], atol=1e-6)
    np.testing.assert_allclose(vel[-1], vel[0], atol=1e-9)


def test_a_phase_under_half_a_step_is_one_sample():
    entry = np.array([1.0, 2.0, -300.0])
    pos, vel = _straight(entry, 30.0, 4.0, speed=100.0, dt=0.1)        # 0.4 of a step
    assert pos.shape == (1, 3)
    np.testing.assert_array_equal(pos[0], entry)
    pos, _ = _climb(entry, 30.0, 100.0, -300.0, -300.3, pitch_deg=5.0, dt=0.1)  # 0.34 of a step
    assert pos.shape == (1, 3)
    np.testing.assert_array_equal(pos[0], entry)
    pos, vel, exit_hdg = _turn(entry, 30.0, 30.01, 100.0, -300.0, 3000.0, 0.1)
    assert pos.shape == (1, 3)
    assert exit_hdg == pytest.approx(30.0)
    np.testing.assert_allclose(vel[0], [100 * np.cos(np.radians(30)), 100 * np.sin(np.radians(30)), 0])


def test_a_join_after_a_one_sample_turn_starts_the_leg_there():
    # A waypoint almost dead ahead needs no turn: the turn is one sample,
    # and the leg starts from it with its own velocity.
    turn = (np.array([[0.0, 0, 0]]), np.array([[1.0, 0, 0]]))
    leg = (np.array([[0.0, 0, 0], [1, 0, 0], [2, 0, 0]]),
           np.array([[1.0, 0.1, 0], [1, 0.1, 0], [1, 0.1, 0]]))
    pos, vel = _join([turn, leg])
    np.testing.assert_array_equal(pos, leg[0])
    np.testing.assert_array_equal(vel, leg[1])


def test_a_loiter_after_a_climb_flies_at_the_new_altitude(tmp_path):
    # The loiter and the next leg start from the altitude the climb reached,
    # so the climb is flown once, not again on the next leg.
    mission = tmp_path / "climb_loiter.yaml"
    mission.write_text("""name: climb into a loiter
departure: {lat_deg: 18.0, lon_deg: -67.0, alt_ft: 0.0, nav_bank_angle_deg: 25.0}
simulation_time: {dt_s: 0.1}
phases:
  - {type: ground_roll, heading_deg: 90.0, run_length_m: 1500.0, speed_final_kt: 150.0}
  - {type: takeoff, heading_deg: 90.0, pitch_deg: 5.0, speed_kt: 250.0, duration_s: 10.0}
  - {type: climb, pitch_deg: 5.0, speed_kt: 250.0, to_altitude_ft: 5000.0}
  - type: waypoint
    lat_deg: 18.0
    lon_deg: -66.6
    alt_ft: 8000.0
    loiter: {n_turns: 1, bank_angle_deg: 30.0}
  - {type: waypoint, lat_deg: 18.0, lon_deg: -66.3, alt_ft: 8000.0}
""", encoding="utf-8")
    result = build_trajectory(str(mission))
    h_ft = result.truth.h_b / 0.3048
    assert h_ft.max() == pytest.approx(8000.0, abs=1.0)
    assert h_ft[-1] == pytest.approx(8000.0, abs=1.0)


def test_heading_is_held_at_low_speed():
    # Start from a standstill heading 120°, roll out, stop and stand: the
    # heading stays 120° throughout, with no roll, though v is zero at the
    # ends and its direction there would read north.
    hdg = np.radians(120.0)
    speed = np.concatenate([np.linspace(0.0, 30.0, 61), np.linspace(30.0, 0.0, 61), np.zeros(20)])
    v = np.column_stack([speed * np.cos(hdg), speed * np.sin(hdg), np.zeros_like(speed)])
    v[-20:, :2] += 1e-4 * np.array([1.0, -1.0])   # noise while all but stopped
    euler = _euler_from_velocity(v, 0.1, 9.8)
    np.testing.assert_allclose(np.degrees(euler[:, 2]), 120.0, atol=1e-9)
    np.testing.assert_allclose(euler[:, 0], 0.0, atol=1e-9)


@pytest.mark.parametrize("path", MISSIONS_WITH_WAYPOINTS, ids=lambda p: p.name)
def test_a_mission_starts_on_its_runway_heading(path):
    truth = build_trajectory(str(path)).truth
    heading = yaml.safe_load(path.read_text(encoding="utf-8"))["start"]["on_ground"]["heading_deg"]
    assert np.degrees(truth.euler_nb[0, 2]) % 360.0 == pytest.approx(heading % 360.0, abs=1e-6)
    assert abs(truth.euler_nb[0, 0]) < 1e-9


AIRBORNE_START = """format: 2
start:
  airborne: {lat_deg: 18.5, lon_deg: -67.0, alt_ft: 5000.0, heading_deg: 90.0, speed_kt: 250.0}
simulation_time: {dt_s: 0.1}
phases:
"""


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
@pytest.mark.parametrize("leg", [
    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.76, alt_ft: 8000,"
    " loiter: {bank_angle_deg: 25, n_turns: 1}}\n"
    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.4, alt_ft: 8000}\n",
    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.92, alt_ft: 3000}\n"
    "  - {type: waypoint, lat_deg: 18.8, lon_deg: -66.92, alt_ft: 3000}\n",
    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.9, alt_ft: 7000}\n"
    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.8, alt_ft: 5000}\n",
    "  - {type: climb, pitch_deg: 10, speed_kt: 270, to_altitude_ft: 8000}\n"
    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.84, alt_ft: 5000}\n",
    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.9, alt_ft: 7000}\n"
    "  - {type: climb, pitch_deg: 5, speed_kt: 250, to_altitude_ft: 8000}\n",
], ids=["climb-into-loiter", "dogleg-descent", "reverse-slope",
        "climb-before-descent", "climb-after-fix"])
def test_waypoint_level_off(tmp_path, tau_i, leg):
    path = tmp_path / "arrival.yaml"
    path.write_text(AIRBORNE_START + leg, encoding="utf-8")
    truth = build_trajectory(str(path), tau_i=tau_i).truth
    _check_waypoints(path, truth)
    pitch = np.degrees(truth.euler_nb[:, 1])
    assert pitch.min() >= -6.0 and pitch.max() <= 15.0
    assert np.max(np.abs(truth.v_eb_n_dot[:, 2])) < 0.5 * 9.81
    assert np.max(np.abs(np.degrees(truth.euler_nb[:, 0]))) < 25.1


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
@pytest.mark.parametrize("alt_ft, defaults, limit", [
    (7000, "", "15 deg"), (4000, "", "6 deg"), (6100, "", "0.5 g"),
    (6000, "defaults: {max_climb_angle_deg: 4}\n", "4"),
    (4500, "defaults: {max_descent_angle_deg: 2}\n", "2"),
])
def test_unreachable_waypoint(tmp_path, tau_i, alt_ft, defaults, limit):
    path = tmp_path / "short.yaml"
    text = defaults + AIRBORNE_START + (
        "  - type: waypoint\n    lat_deg: 18.5\n    lon_deg: -66.97\n"
        f"    alt_ft: {alt_ft}\n")
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ConfigError, match="waypoint 1") as exc:
        build_trajectory(str(path), tau_i=tau_i)
    assert exc.value.file == path.name and exc.value.line == len(text.splitlines())
    assert limit in exc.value.reason


@pytest.mark.parametrize("tau_i, lon", [(0.1, -66.938367), (1.0, -66.935080)])
def test_waypoint_too_close_after_climb(tmp_path, tau_i, lon):
    # Two seconds after reaching the target, the smoothed climb is still low.
    path = tmp_path / "short.yaml"
    path.write_text(AIRBORNE_START +
                    "  - {type: climb, pitch_deg: 10, speed_kt: 250, to_altitude_ft: 8000}\n"
                    f"  - {{type: waypoint, lat_deg: 18.5, lon_deg: {lon}, alt_ft: 8000}}\n"
                    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.8, alt_ft: 8000}\n",
                    encoding="utf-8")
    with pytest.raises(ConfigError, match="line 7: waypoint 1"):
        build_trajectory(str(path), tau_i=tau_i)


FIRST_PHASES = {
    "turn": "  - {type: waypoint, lat_deg: 18.8, lon_deg: -66.9, alt_ft: 6000.0}\n",
    # Within half a step of the start's heading, so the turn is one sample.
    "straight": "  - {type: waypoint, lat_deg: 18.5000001, lon_deg: -66.7, alt_ft: 5000.0}\n",
    "climb": "  - {type: climb, pitch_deg: 5.0, speed_kt: 250.0, to_altitude_ft: 8000.0}\n",
    "mach": "  - {type: speed_ramp, duration_s: 30, speed_end_mach: 0.5}\n"
            "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.6, alt_ft: 5000.0}\n",
}


@pytest.mark.parametrize("dt, oversample", [(0.1, None), (1.0, None), (1.0, 5)])
@pytest.mark.parametrize("first", FIRST_PHASES)
def test_an_airborne_mission_starts_where_and_as_it_says(tmp_path, first, dt, oversample):
    # Steady flight before the first phase keeps the smoothing of a turn or
    # climb from reaching back to the samples the starting attitude and
    # rates are worked out from: the first three, with an oversampled truth.
    mission = tmp_path / "airborne.yaml"
    mission.write_text(AIRBORNE_START + FIRST_PHASES[first], encoding="utf-8")
    truth = build_trajectory(str(mission), tau_i=dt, oversample=oversample).truth
    assert np.degrees(truth.L_b[0]) == pytest.approx(18.5, abs=1e-12)
    assert np.degrees(truth.lambda_b[0]) == pytest.approx(-67.0, abs=1e-12)
    assert truth.h_b[0] == pytest.approx(5000.0 * FT, abs=1e-9)
    # Without oversampling these are the samples the starting rates use; with
    # it, the truth's samples are a whole IMU interval apart and only the
    # first velocity and the roll below say how the start was built.
    steady = 3 if oversample is None else 1
    np.testing.assert_allclose(truth.v_eb_n[:steady], [[0.0, 250.0 * KT, 0.0]] * steady, atol=1e-9)
    np.testing.assert_allclose(np.degrees(truth.euler_nb[0]), [0.0, 0.0, 90.0], atol=1e-12)


def test_an_airborne_start_sets_the_speed_of_sound_for_a_mach_ramp(tmp_path):
    mission = tmp_path / "airborne.yaml"
    mission.write_text(AIRBORNE_START + FIRST_PHASES["mach"], encoding="utf-8")
    truth = build_trajectory(str(mission), tau_i=0.1).truth
    a_5000_ft = 340.294 * np.sqrt((288.15 - 0.0065 * 5000.0 * FT) / 288.15)
    # The last leg scales its speed by under 0.1% to end on its waypoint.
    assert np.linalg.norm(truth.v_eb_n[-1]) == pytest.approx(0.5 * a_5000_ft, rel=1e-3)


def test_an_airborne_mission_passes_the_zero_noise_round_trip(tmp_path):
    from tools.validation_scenarios import navigate
    mission = tmp_path / "airborne.yaml"
    mission.write_text(AIRBORNE_START + FIRST_PHASES["turn"], encoding="utf-8")
    truth = build_trajectory(str(mission), tau_i=1.0).truth
    run = navigate(truth)
    assert np.linalg.norm(run.nav.r_lb_l - truth.r_lb_l, axis=1).max() < 1e-6


@pytest.mark.parametrize("back_lat", [18.0, 17.973, 18.027])
def test_a_course_reversal_turns_one_way_at_the_set_bank(tmp_path, back_lat):
    # A waypoint behind the aircraft needs a turn of about 180°. Re-choosing
    # the shorter way round on each refinement used to flip it from side to
    # side and leave a heading step, which showed as a roll spike.
    mission = tmp_path / "reversal.yaml"
    mission.write_text(f"""name: reversal
departure: {{lat_deg: 18.0, lon_deg: -67.0, alt_ft: 0.0, nav_bank_angle_deg: 25.0}}
simulation_time: {{dt_s: 0.1}}
phases:
  - {{type: ground_roll, heading_deg: 90.0, run_length_m: 1500.0, speed_final_kt: 150.0}}
  - {{type: takeoff, heading_deg: 90.0, pitch_deg: 5.0, speed_kt: 250.0, duration_s: 10.0}}
  - {{type: climb, pitch_deg: 5.0, speed_kt: 250.0, to_altitude_ft: 5000.0}}
  - {{type: waypoint, lat_deg: 18.0, lon_deg: -66.5, alt_ft: 5000.0}}
  - {{type: waypoint, lat_deg: {back_lat}, lon_deg: -67.0, alt_ft: 5000.0}}
""", encoding="utf-8")
    truth = build_trajectory(str(mission)).truth
    assert np.degrees(np.abs(truth.euler_nb[:, 0])).max() < 25.5
    L, lam = np.radians(back_lat), np.radians(-67.0)
    from ins_sim.core.earth_model import wgs84_radii
    R_N, R_E = wgs84_radii(L)
    miss = np.hypot((truth.L_b - L) * (R_N + truth.h_b),
                    (truth.lambda_b - lam) * (R_E + truth.h_b) * np.cos(L))
    assert miss.min() < 100.0
