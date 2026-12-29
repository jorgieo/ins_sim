import os
from pathlib import Path

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation as Rot

from ins_sim.config.checks import ConfigError, read_mission
from ins_sim.trajectory.spline import NEDSplinePath
from ins_sim.trajectory.kinematics import (
    TruthTrajectory, build_trajectory, _euler_from_velocity,
    _ground_roll, _meridian_arc, _rhumb_line, _advance_geodetic, _NedPosition,
    _straight, _climb, _turn, _orbit, _join, _dubins, _racetrack, build_trajectory_from_config,
    _changing, _fly_pattern, _figure_eight, _raster,
)
from ins_sim.config.checks import read_mission_text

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


def test_a_later_ground_roll_needs_a_landing_that_stops(tmp_path):
    path = _mission(tmp_path, ROLL_AND_TAKEOFF + ROLL_AND_TAKEOFF[:1])
    with pytest.raises(ValueError, match="must be the first phase, or come straight after a "
                                         "'landing'"):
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
    Path(__file__).resolve().parents[2] / "docs" / "examples" / "missions" / "training_sortie.yaml",
]
RACETRACKS = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "bqn_racetrack.yaml"
EIGHTS = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "bqn_figure_eight.yaml"
RASTERS = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "bqn_raster.yaml"


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
@pytest.mark.parametrize("path", MISSIONS_WITH_WAYPOINTS + [RACETRACKS, EIGHTS, RASTERS],
                         ids=lambda p: p.name)
def test_missions_reach_their_waypoints(path, tau_i):
    # Legs are aimed from the turn exit along the rhumb line, and every
    # phase ends on a whole step, so the truth passes over each fix at its
    # altitude. It missed them by kilometres when legs were measured from
    # the turn start on a flat Earth.
    truth = build_trajectory(str(path), tau_i=tau_i).truth
    _check_waypoints(path, truth)
    assert np.max(np.abs(truth.v_eb_n_dot[:, 2])) < 0.5 * 9.81


def _check_waypoints(path, truth):
    phases = yaml.safe_load(path.read_text(encoding="utf-8"))["phases"]
    _check_arrivals(phases, truth)


def _check_arrivals(phases, truth):
    from ins_sim.core.earth_model import wgs84_radii
    for phase in phases:
        if phase["type"] != "waypoint":
            continue
        L, lam = np.radians(phase["lat_deg"]), np.radians(phase["lon_deg"])
        R_N, R_E = wgs84_radii(L)
        north = (truth.L_b - L) * (R_N + truth.h_b)
        east = (truth.lambda_b - lam) * (R_E + truth.h_b) * np.cos(L)
        miss = np.hypot(north, east)
        # On arrival: a pattern may pass over the fix again, at its exit altitude.
        near = np.flatnonzero(miss < 50.0)
        assert near.size, phase
        gaps = np.flatnonzero(np.diff(near) > 1)
        first = near[: gaps[0] + 1] if len(gaps) else near
        k = int(first[miss[first].argmin()])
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
    pos, vel = _orbit(np.array([5.0, 7.0, -900.0]), 40.0, 128.6, -900.0, 2, 3000.0, dt=dt)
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
    heading = read_mission(path)["start"]["on_ground"]["heading_deg"]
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
    " pattern: {type: orbit, bank_angle_deg: 25, turns: 1}}\n"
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
    (7000, "", "0.5 g"), (4000, "", "6 deg"), (6100, "", "0.5 g"),
    (6000, "defaults: {max_climb_angle_deg: 4}\n", "max_climb_angle_deg = 4 deg"),
    (4500, "defaults: {max_descent_angle_deg: 2}\n", "max_descent_angle_deg = 2 deg"),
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
    # Only an angle error names the angle limit: raising it can't fix the others.
    assert ("_angle_deg" in exc.value.reason) == ("angle limit" in exc.value.reason)


@pytest.mark.parametrize("tau_i", [0.1, 0.3, 1.0, 1.5])
@pytest.mark.parametrize("alt_ft, limit", [(5600, "max_climb_angle_deg"),
                                            (4400, "max_descent_angle_deg")])
def test_waypoint_angle_limit_below_acceleration_limit(tmp_path, tau_i, alt_ft, limit):
    # The vertical speed is well below the 0.5 g bound in both directions.
    path = tmp_path / "angle.yaml"
    path.write_text(f"defaults: {{{limit}: 2}}\n" + AIRBORNE_START +
                    f"  - {{type: waypoint, lat_deg: 18.5, lon_deg: -66.96, alt_ft: {alt_ft}}}\n",
                    encoding="utf-8")
    with pytest.raises(ConfigError, match=f"line 7: waypoint 1: .*angle limit .*{limit}"):
        build_trajectory(str(path), tau_i=tau_i)


@pytest.mark.parametrize("tau_i", [0.1, 0.3, 1.0, 1.5])
@pytest.mark.parametrize("pitch, alt_ft, lon", [
    (15, 8000, -66.5), (10, 8000, -66.5), (15, 5002, -66.99),
])
def test_level_waypoint_after_explicit_climb(tmp_path, tau_i, pitch, alt_ft, lon):
    # The climb's pushover can exceed 0.5 g, even with a long level leg.
    # The climb to 5002 ft is shorter than half a step at all four rates.
    path = tmp_path / "level.yaml"
    path.write_text(AIRBORNE_START +
                    f"  - {{type: climb, pitch_deg: {pitch}, speed_kt: 280,"
                    f" to_altitude_ft: {alt_ft}}}\n"
                    f"  - {{type: waypoint, lat_deg: 18.5, lon_deg: {lon}, alt_ft: {alt_ft}}}\n",
                    encoding="utf-8")
    truth = build_trajectory(str(path), tau_i=tau_i).truth
    assert truth.h_b[-1] == pytest.approx(alt_ft * 0.3048, abs=1.0)
    if pitch == 15 and alt_ft == 8000:
        assert np.max(np.abs(truth.v_eb_n_dot[:, 2])) > 0.5 * 9.81


@pytest.mark.parametrize("tau_i", [0.1, 0.3, 1.0, 1.5])
@pytest.mark.parametrize("alt_ft", [7700, 7730])
def test_waypoint_acceleration_limit_in_seconds(tmp_path, tau_i, alt_ft):
    # The same two fixes bracket the 0.5 g limit at every sample interval.
    path = tmp_path / "slope.yaml"
    path.write_text(AIRBORNE_START +
                    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.9, alt_ft: 5000}\n"
                    f"  - {{type: waypoint, lat_deg: 18.5, lon_deg: -66.85, alt_ft: {alt_ft}}}\n",
                    encoding="utf-8")
    if alt_ft == 7730:
        with pytest.raises(ConfigError, match="line 7: waypoint 2: .*0.5 g"):
            build_trajectory(str(path), tau_i=tau_i)
    else:
        truth = build_trajectory(str(path), tau_i=tau_i).truth
        _check_waypoints(path, truth)
        assert np.max(np.abs(truth.v_eb_n_dot[:, 2])) < 0.5 * 9.80665


@pytest.mark.parametrize("tau_i", [0.1, 0.3, 1.0, 1.5])
@pytest.mark.parametrize("delta_ft", [-3.29, -3.28, 3.28, 3.29])
def test_short_leg_uses_only_the_arrival_tolerance(tmp_path, tau_i, delta_ft):
    # About four seconds between fixes, too little for two level-offs.
    # 3.28 ft is just under 1 m and 3.29 ft is just over it.
    path = tmp_path / "residual.yaml"
    path.write_text(AIRBORNE_START +
                    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.9, alt_ft: 5000}\n"
                    f"  - {{type: waypoint, lat_deg: 18.5, lon_deg: -66.895, alt_ft: {5000 + delta_ft}}}\n",
                    encoding="utf-8")
    if abs(delta_ft) * 0.3048 > 1.0:
        with pytest.raises(ConfigError, match="line 7: waypoint 2"):
            build_trajectory(str(path), tau_i=tau_i)
    else:
        truth = build_trajectory(str(path), tau_i=tau_i).truth
        _check_waypoints(path, truth)
        np.testing.assert_allclose(truth.h_b, 5000 * 0.3048)


@pytest.mark.parametrize("tau_i", [0.1, 0.3, 1.0, 1.5])
def test_small_altitude_change_is_flown_when_it_fits(tmp_path, tau_i):
    path = tmp_path / "small.yaml"
    path.write_text(AIRBORNE_START +
                    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.9, alt_ft: 5002}\n"
                    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.8, alt_ft: 5002}\n",
                    encoding="utf-8")
    truth = build_trajectory(str(path), tau_i=tau_i).truth
    _check_waypoints(path, truth)
    # Halfway along the next level leg, the smoothing tails have died out.
    k = np.argmin(np.abs(truth.lambda_b - np.radians(-66.85)))
    assert truth.h_b[k] == pytest.approx(5002 * 0.3048, abs=1e-6)


@pytest.mark.parametrize("tau_i", [0.1, 0.3, 1.0, 1.5])
def test_waypoint_too_close_after_climb(tmp_path, tau_i):
    # A slower airborne start keeps the fix just ahead of the climb
    # at every step. The smoothed climb is still low on the first pass.
    path = tmp_path / "short.yaml"
    path.write_text(AIRBORNE_START.replace("speed_kt: 250.0", "speed_kt: 120.0") +
                    "  - {type: climb, pitch_deg: 10, speed_kt: 250, to_altitude_ft: 8000}\n"
                    "  - {type: waypoint, lat_deg: 18.5, lon_deg: -66.94265, alt_ft: 8000}\n"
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


def test_a_mach_ramp_above_the_tropopause_flies_the_constant_speed_of_sound(tmp_path):
    mission = tmp_path / "high.yaml"
    text = (AIRBORNE_START + FIRST_PHASES["mach"]).replace("alt_ft: 5000.0", "alt_ft: 45000.0")
    mission.write_text(text.replace("speed_end_mach: 0.5", "speed_end_mach: 0.8"),
                       encoding="utf-8")
    result = build_trajectory(str(mission), tau_i=0.1)
    assert result.v_sprint / KT == pytest.approx(458.9, abs=0.05)
    assert np.linalg.norm(result.truth.v_eb_n[-1]) / KT == pytest.approx(458.9, rel=1e-3)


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


# =========================================================================
# Racetrack (#155)
# =========================================================================
def _fly_exact(start, hdg_deg, segments, R_turn):
    """Flies Dubins segments as exact arcs and lines: the end (North, East) and heading."""
    p, psi = np.asarray(start, dtype=float), np.radians(hdg_deg)
    for kind, value in segments:
        if kind == "straight":
            p = p + value * np.array([np.cos(psi), np.sin(psi)])
        else:
            right = 1.0 if value >= 0 else -1.0
            centre = p + right * R_turn * np.array([-np.sin(psi), np.cos(psi)])
            psi += np.radians(value)
            p = centre - right * R_turn * np.array([-np.sin(psi), np.cos(psi)])
    return p, np.degrees(psi)


def test_a_dubins_path_ends_on_its_pose():
    rng = np.random.default_rng(155)
    for _ in range(2000):
        start, end = rng.uniform(-5000.0, 5000.0, (2, 2))
        if rng.random() < 0.5:
            end = start + rng.uniform(-2500.0, 2500.0, 2)   # within a few turn radii
        hdg_start, hdg_end = rng.uniform(0.0, 360.0, 2)
        segments = _dubins(start, hdg_start, end, hdg_end, 1000.0)
        assert len(segments) == 3
        p, hdg = _fly_exact(start, hdg_start, segments, 1000.0)
        np.testing.assert_allclose(p, end, atol=1e-6)
        assert (hdg - hdg_end + 180.0) % 360.0 - 180.0 == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize("turns", [1.0, -1.0])
def test_on_the_inbound_course_the_join_is_one_180_turn(turns):
    # Abeam the fix on the outbound heading is one half-circle away.
    psi = np.radians(72.0)
    abeam = turns * 2000.0 * np.array([-np.sin(psi), np.cos(psi)])
    segments = _dubins(np.zeros(2), 72.0, abeam, 252.0, 1000.0)
    turned = [value for kind, value in segments if kind == "turn"]
    assert sorted(turned, key=abs) == [pytest.approx(0.0, abs=1e-9)] * (len(turned) - 1) + [
        pytest.approx(turns * 180.0)]
    assert all(value == pytest.approx(0.0, abs=1e-9) for kind, value in segments
               if kind == "straight")


def _racetrack_mission(pattern, dt_s=0.1):
    return read_mission_text(f"""\
format: 2
simulation_time: {{dt_s: {dt_s}}}
start:
  airborne: {{lat_deg: 18.5, lon_deg: -67.0, alt_ft: 10000, heading_deg: 90, speed_kt: 220}}
phases:
  - type: waypoint
    lat_deg: 18.55
    lon_deg: -66.7
    alt_ft: 10000
    pattern: {{type: racetrack, {pattern}}}
  - type: speed_ramp
    duration_s: 30
    speed_end_kt: 220
""")


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
@pytest.mark.parametrize("pattern", [
    "laps: 3",                                          # on the course flown in, about 076
    "laps: 2, inbound_course_deg: 270",                 # arriving the other way
    "laps: 2, inbound_course_deg: 0, turns: left",
    "laps: 2, inbound_course_deg: 180",
    "laps: 2, inbound_course_deg: 77",                  # just past the course flown in
    "laps: 1, leg_length_nm: 6",
])
def test_a_racetrack_passes_over_its_fix_on_every_lap(pattern, tau_i):
    from ins_sim.core.earth_model import wgs84_radii
    truth = build_trajectory_from_config(_racetrack_mission(pattern), tau_i=tau_i).truth
    L, lam = np.radians(18.55), np.radians(-66.7)
    R_N, R_E = wgs84_radii(L)
    miss = np.hypot((truth.L_b - L) * (R_N + truth.h_b),
                    (truth.lambda_b - lam) * (R_E + truth.h_b) * np.cos(L))
    passes = [k for k in range(1, len(miss) - 1)
              if miss[k] <= miss[k - 1] and miss[k] < miss[k + 1] and miss[k] < 10.0]
    laps = int(pattern.split(",")[0].split(":")[1])
    assert len(passes) == laps + 1                      # arriving, then once a lap
    assert truth.h_b.min() == pytest.approx(10000 * 0.3048, abs=1.0)    # level throughout


def test_a_leg_time_is_a_leg_length_at_the_speed():
    nm = 60.0 * 220 * 0.514444 / 1852.0                # one minute at 220 kt
    by_time = build_trajectory_from_config(_racetrack_mission("laps: 1, leg_time_min: 1"))
    by_length = build_trajectory_from_config(_racetrack_mission(f"laps: 1, leg_length_nm: {nm!r}"))
    by_default = build_trajectory_from_config(_racetrack_mission("laps: 1"))
    np.testing.assert_allclose(by_length.truth.L_b, by_time.truth.L_b, rtol=0, atol=1e-12)
    np.testing.assert_array_equal(by_default.truth.L_b, by_time.truth.L_b)


@pytest.mark.parametrize("turns", ["right", "left"])
def test_racetrack_legs_and_turns_have_their_size(turns):
    # At the equator, inbound due north: the outbound leg runs leg_m from
    # abeam the fix, 2R to the side of the turns, and the far turn reaches
    # R beyond it. A turn ending on a whole step changes R by up to 0.08%.
    speed, R, leg_m, dt = 100.0, 2000.0, 5000.0, 0.1
    pos, vel, hdg, *_ = _racetrack(np.zeros(3), _NedPosition(0.0, 0.0, 0.0), 0.0, speed, R, (0.0, 0.0),
                               0.0, leg_m, 2, turns, dt)
    side = 1.0 if turns == "right" else -1.0
    assert pos[:, 0].min() == pytest.approx(-(leg_m + R), abs=5.0)
    assert (side * pos[:, 1]).max() == pytest.approx(2.0 * R, abs=5.0)
    assert (side * pos[:, 1]).min() == pytest.approx(0.0, abs=5.0)
    assert np.hypot(*pos[-1, :2]) < 0.5                 # back on the fix
    assert (hdg + 180.0) % 360.0 - 180.0 == pytest.approx(0.0, abs=0.01)
    # In the turns, the radius is v / turn rate.
    rate = np.abs(np.diff(np.unwrap(np.arctan2(vel[:, 1], vel[:, 0])))) / dt
    turning = rate > 0.5 * speed / R
    np.testing.assert_allclose(speed / rate[turning], R, rtol=2e-3)
    # Two laps of two half circles and two legs of leg_m.
    assert len(pos) - 1 == pytest.approx(2 * (2 * np.pi * R + 2 * leg_m) / (speed * dt), abs=8)


@pytest.mark.parametrize("hdg_in, dt_s", [(90.0, 0.1), (20.0, 1.0)])   # on course, and a join
def test_an_east_west_hold_far_north_keeps_its_laps(hdg_in, dt_s):
    # At 60 deg N the meridians converge, so each lap ends on the fix a
    # little away from where the flat frame put it; at 1 s a small final
    # join turn is dropped. Neither may change a later lap: measured from
    # the first lap's fix, each lap was 0.3 s shorter than the last.
    from ins_sim.core.earth_model import wgs84_radii
    text = f"""\
format: 2
simulation_time: {{dt_s: {dt_s}}}
start:
  airborne: {{lat_deg: 60.0, lon_deg: 10.0, alt_ft: 10000, heading_deg: {hdg_in}, speed_kt: 220}}
phases:
  - type: waypoint
    lat_deg: 60.0
    lon_deg: 10.3
    alt_ft: 10000
    pattern: {{type: racetrack, inbound_course_deg: 90, leg_length_nm: 5, laps: 6}}
  - type: speed_ramp
    duration_s: 30
    speed_end_kt: 220
"""
    truth = build_trajectory_from_config(read_mission_text(text)).truth
    L, lam = np.radians(60.0), np.radians(10.3)
    R_N, R_E = wgs84_radii(L)
    miss = np.hypot((truth.L_b - L) * (R_N + truth.h_b),
                    (truth.lambda_b - lam) * (R_E + truth.h_b) * np.cos(L))
    passes = [k for k in range(1, len(miss) - 1)
              if miss[k] <= miss[k - 1] and miss[k] < miss[k + 1] and miss[k] < 10.0]
    assert len(passes) == 7                             # arriving, then once a lap
    lap_steps = np.diff(passes[1:])                     # the laps after the first
    assert lap_steps.max() - lap_steps.min() <= 1
    # The next phase flies on along the inbound course.
    assert np.degrees(truth.euler_nb[-1, 2]) % 360.0 == pytest.approx(90.0, abs=0.1)


# =========================================================================
# Pattern exits (#156)
# =========================================================================
@pytest.mark.parametrize("kind", ["turn", "straight"])
def test_a_changing_segment_ends_on_its_length_speed_and_altitude(kind):
    # 2000 m of path, 110 to 90 m/s, down 150 m at a steady flight-path angle.
    R, dt = 1000.0, 0.1
    shape = dict(delta_deg=np.degrees(2.0)) if kind == "turn" else dict(dist_m=2000.0)
    pos, vel, hdg = _changing(np.array([5.0, 7.0, -900.0]), 30.0, 110.0, 90.0, -750.0, R, dt,
                              **shape)
    assert pos[-1, 2] == pytest.approx(-750.0, abs=1e-9)
    speed = np.linalg.norm(vel, axis=1)
    assert speed[0] == pytest.approx(110.0, rel=1e-3) and speed[-1] == pytest.approx(90.0, rel=1e-3)
    gamma = np.arctan2(vel[:, 2], np.hypot(vel[:, 0], vel[:, 1]))
    np.testing.assert_allclose(gamma, gamma[0], atol=1e-12)          # one flight-path angle
    if kind == "turn":
        assert hdg == pytest.approx(30.0 + np.degrees(2.0))
        np.testing.assert_allclose(np.hypot(*(pos[:, :2] - pos[0, :2]).T).max(),
                                   2 * R * np.sin(1.0), rtol=1e-3)    # the chord of 2 rad
    else:
        assert np.hypot(*(pos[-1, :2] - pos[0, :2])) == pytest.approx(2000.0, abs=1e-9)


EXITS = [
    "{type: orbit, turns: 3, exit: {alt_ft: 7000, speed_kt: 180}}",
    "{type: orbit, turns: 3, exit: {alt_ft: 11000, change: last_leg}}",
    "{type: orbit, turns: 1, exit: {speed_kt: 250}}",
    "{type: racetrack, laps: 3, exit: {alt_ft: 7000, speed_kt: 180}}",
    "{type: racetrack, laps: 3, inbound_course_deg: 270, exit: {alt_ft: 7000, speed_kt: 250}}",
    "{type: racetrack, laps: 2, exit: {alt_ft: 9500, speed_kt: 180, change: last_leg}}",
    "{type: figure_eight, loops: 2, exit: {alt_ft: 8000, speed_kt: 190}}",
    "{type: figure_eight, loops: 2, axis_deg: 0, exit: {alt_ft: 11000, speed_kt: 200, "
    "change: last_leg}}",                               # joined, then the last circle
    "{type: raster, lines: 3, line_length_nm: 4, line_spacing_m: 6000, "
    "exit: {alt_ft: 8000, speed_kt: 190}}",
    "{type: raster, lines: 4, line_length_nm: 3, line_spacing_m: 1500, track_deg: 0, "
    "exit: {alt_ft: 11000, speed_kt: 200, change: last_leg}}",   # joined, then the last line
]


def _exit_mission(pattern, dt_s):
    return read_mission_text(f"""\
format: 2
simulation_time: {{dt_s: {dt_s}}}
start:
  airborne: {{lat_deg: 18.5, lon_deg: -67.0, alt_ft: 10000, heading_deg: 90, speed_kt: 220}}
phases:
  - type: waypoint
    lat_deg: 18.55
    lon_deg: -66.7
    alt_ft: 10000
    pattern: {pattern}
  - type: speed_ramp
    duration_s: 60
    speed_end_kt: 200
""")


def _pattern_of(cfg, dt):
    """The waypoint's pattern flown alone, from the fix, at 220 kt and 10,000 ft."""
    return _fly_pattern(cfg["phases"][0]["pattern"], np.zeros(3),
                        _NedPosition(np.radians(18.55), np.radians(-66.7), 3048.0), 76.0, 220 * 0.514444,
                        0.0, 3048.0, (18.55, -66.7), 25.0, 3048.0, dt)


@pytest.mark.parametrize("tau_i", [0.1, 0.3, 1.0, 1.5])
def test_a_shallow_exit_can_use_the_whole_orbit(tau_i):
    # The original slope already meets the arrival tolerance. Shortening
    # the descent by four seconds would push it past the configured limit.
    cfg = read_mission_text(f"""format: 2
simulation_time: {{dt_s: {tau_i}}}
defaults: {{max_descent_angle_deg: 1}}
start:
  airborne: {{lat_deg: 18.5, lon_deg: -67, alt_ft: 5000, heading_deg: 90, speed_kt: 100}}
phases:
  - type: waypoint
    lat_deg: 18.5
    lon_deg: -66.9
    alt_ft: 5000
    pattern: {{type: orbit, turns: 1, exit: {{alt_ft: 4795}}}}
  - {{type: speed_ramp, duration_s: 30, speed_end_kt: 100}}
""")
    truth = build_trajectory_from_config(cfg, tau_i=tau_i).truth
    _check_arrivals(cfg["phases"], truth)
    assert truth.h_b[-1] == pytest.approx(4795 * FT, abs=1e-6)


@pytest.mark.parametrize("dt", [0.1, 1.0])
@pytest.mark.parametrize("pattern", EXITS)
def test_a_pattern_ends_on_its_exit_altitude_and_speed(pattern, dt):
    cfg = _exit_mission(pattern, dt)
    exit_ = cfg["phases"][0]["pattern"]["exit"]
    pos, vel, _, speed_exit, alt_exit_m = _pattern_of(cfg, dt)
    alt_ft = exit_.get("alt_ft", 10000)
    assert alt_exit_m == pytest.approx(alt_ft * 0.3048)
    assert -pos[-1, 2] == pytest.approx((alt_ft - 10000) * 0.3048, abs=1.0)
    speed_kt = exit_.get("speed_kt", 220)
    assert np.linalg.norm(vel[-1]) / 0.514444 == pytest.approx(speed_kt, abs=0.5)
    assert speed_exit == pytest.approx(speed_kt * 0.514444)
    # The truth settles on them once the velocity smoothing has passed,
    # and flies on from there.
    truth = build_trajectory_from_config(cfg).truth
    _check_arrivals(cfg["phases"], truth)
    k = len(truth.t) - 1 - int(round(45.0 / dt))         # 15 s into the last 60 s
    assert truth.h_b[k] == pytest.approx(alt_ft * 0.3048, abs=1.0)


@pytest.mark.parametrize("dt", [0.1, 1.0])
@pytest.mark.parametrize("pattern", [p for p in EXITS if "racetrack" in p])
def test_a_racetrack_that_changes_still_passes_its_fix_every_lap(pattern, dt):
    from ins_sim.core.earth_model import wgs84_radii
    truth = build_trajectory_from_config(_exit_mission(pattern, dt)).truth
    L, lam = np.radians(18.55), np.radians(-66.7)
    R_N, R_E = wgs84_radii(L)
    miss = np.hypot((truth.L_b - L) * (R_N + truth.h_b),
                    (truth.lambda_b - lam) * (R_E + truth.h_b) * np.cos(L))
    passes = [k for k in range(1, len(miss) - 1)
              if miss[k] <= miss[k - 1] and miss[k] < miss[k + 1] and miss[k] < 10.0]
    assert len(passes) == int(pattern.split("laps: ")[1][0]) + 1


def test_a_figure_eight_last_leg_change_holds_until_the_last_circle():
    pos, vel, *_ = _pattern_of(_exit_mission(EXITS[7], 0.1), 0.1)
    climbing = np.flatnonzero(np.abs(vel[:, 2]) > 1e-9)
    assert pos[climbing[0], 2] == pytest.approx(0.0, abs=1e-9)      # level until then
    R = (220 * 0.514444) ** 2 / (9.80665 * np.tan(np.radians(25.0)))  # the faster speed's
    flown = (np.hypot(vel[climbing[:-1], 0], vel[climbing[:-1], 1]) * 0.1).sum()
    assert flown == pytest.approx(2 * np.pi * R, rel=1e-3)          # one circle
    gamma = np.arctan2(vel[climbing, 2], np.hypot(vel[climbing, 0], vel[climbing, 1]))
    np.testing.assert_allclose(gamma, gamma[0], atol=1e-9)


def test_a_last_leg_change_holds_until_the_last_leg():
    # Two laps of 1-minute legs, the descent on the last inbound leg only.
    cfg = _exit_mission(EXITS[5], 0.1)
    pos, vel, *_ = _pattern_of(cfg, 0.1)
    descending = np.flatnonzero(np.abs(vel[:, 2]) > 1e-9)
    assert pos[descending[0], 2] == pytest.approx(0.0, abs=1e-9)    # level until then
    leg_s = len(vel) - descending[0]                                 # samples on that leg
    assert leg_s * 0.1 == pytest.approx(60.0 * 220 / 200, rel=0.05)  # a leg at about 200 kt
    gamma = np.degrees(np.arctan2(vel[descending, 2], np.hypot(vel[descending, 0],
                                                               vel[descending, 1])))
    np.testing.assert_allclose(gamma, gamma[0], atol=1e-9)
    # Spread over the whole pattern, the same descent is far shallower.
    spread = _exit_mission(EXITS[5].replace(", change: last_leg", ""), 0.1)
    _, vel_s, *_ = _pattern_of(spread, 0.1)
    assert np.abs(vel_s[:, 2]).max() < 0.2 * np.abs(vel[:, 2]).max()


def test_a_pattern_without_an_exit_altitude_holds_the_one_it_starts_at():
    # A level leg may end up to 1 m from the waypoint's altitude; that is
    # no change to fly. Here the pattern starts 0.4 m below it.
    cfg = _exit_mission("{type: orbit, turns: 2}", 0.1)
    pattern = cfg["phases"][0]["pattern"]
    R = (220 * 0.514444) ** 2 / (9.80665 * np.tan(np.radians(25.0)))
    pos, vel, *_ = _fly_pattern(pattern, np.array([0.0, 0.0, 0.4]), _NedPosition(0.3, -1.2, 3047.6), 76.0,
                                220 * 0.514444, 0.4, 3048.0, (18.55, -66.7), 25.0, 3048.0, 0.1)
    pos_o, vel_o = _orbit(np.array([0.0, 0.0, 0.4]), 76.0, 220 * 0.514444, 0.4, 2, R, dt=0.1)
    np.testing.assert_array_equal(pos, pos_o)
    np.testing.assert_array_equal(vel, vel_o)
    # A speed-only exit stays level, too.
    pattern["exit"] = {"speed_kt": 180}
    pos, vel, _, speed_exit, alt_exit_m = _fly_pattern(
        pattern, np.array([0.0, 0.0, 0.4]), _NedPosition(0.3, -1.2, 3047.6), 76.0, 220 * 0.514444, 0.4,
        3048.0, (18.55, -66.7), 25.0, 3048.0, 0.1)
    np.testing.assert_array_equal(pos[:, 2], 0.4)
    np.testing.assert_array_equal(vel[:, 2], 0.0)
    assert np.linalg.norm(vel[-1]) == pytest.approx(180 * 0.514444)


@pytest.mark.parametrize("dist_m", [5.0, 10.0, 25.0])       # 1, 2 and 4 steps
def test_a_short_hard_slowdown_keeps_flying_forward(dist_m):
    # From 100 to 25 m/s in a step or two: over two steps the bump that
    # fixes the length would stop the aircraft, so the steps flown are
    # scaled instead, as is a single step. Over four, the bump is used.
    pos, vel, _ = _changing(np.zeros(3), 0.0, 100.0, 25.0, 0.0, 1000.0, 0.1, dist_m=dist_m)
    assert (vel[:-1, 0] > 0.0).all()
    assert pos[-1, 0] == pytest.approx(dist_m)
    assert (vel[:-1, 0] * 0.1).sum() == pytest.approx(dist_m)          # as the truth steps
    assert np.linalg.norm(vel[-1]) == pytest.approx(25.0)


# =========================================================================
# Figure-eight (#158)
# =========================================================================
def _crossings(truth, lat_deg=18.55, lon_deg=-66.7, within=10.0):
    """Where the truth passes closest to a fix, each time it comes within `within` metres."""
    from ins_sim.core.earth_model import wgs84_radii
    L, lam = np.radians(lat_deg), np.radians(lon_deg)
    R_N, R_E = wgs84_radii(L)
    miss = np.hypot((truth.L_b - L) * (R_N + truth.h_b),
                    (truth.lambda_b - lam) * (R_E + truth.h_b) * np.cos(L))
    return [k for k in range(1, len(miss) - 1)
            if miss[k] <= miss[k - 1] and miss[k] < miss[k + 1] and miss[k] < within]


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
@pytest.mark.parametrize("pattern, joined", [
    ("loops: 2", False),                                # on the course flown in, about 076
    ("loops: 2, axis_deg: 0, first_turn: left", True),
    ("loops: 2, axis_deg: 256", True),                  # arriving the other way
    ("loops: 2, axis_deg: 80", True),                   # just off the course flown in
])
def test_a_figure_eight_crosses_its_fix_on_every_loop(pattern, joined, tau_i):
    truth = build_trajectory_from_config(
        _exit_mission(f"{{type: figure_eight, {pattern}}}", tau_i)).truth
    # Arriving, after the join, then at the end of each of the four circles.
    assert len(_crossings(truth)) == 1 + joined + 4


def test_a_figure_eight_that_changes_crosses_its_fix_on_every_loop():
    cfg = _exit_mission("{type: figure_eight, loops: 2, exit: {alt_ft: 8000, speed_kt: 190}}",
                        0.1)
    truth = build_trajectory_from_config(cfg).truth
    assert len(_crossings(truth)) == 5
    k = len(truth.t) - 1 - int(round(45.0 / 0.1))         # settled, 15 s into the last phase
    assert truth.h_b[k] == pytest.approx(8000 * 0.3048, abs=1.0)


@pytest.mark.parametrize("first_turn", ["right", "left"])
def test_figure_eight_circles_have_the_banks_radius(first_turn):
    # At the equator, axis due north: one circle each side of the axis,
    # each of radius R = v^2 / (g tan(bank)), touching at the fix.
    speed, dt = 100.0, 0.1
    R = speed ** 2 / (9.80665 * np.tan(np.radians(25.0)))
    pos, vel, hdg, length = _figure_eight(np.zeros(3), _NedPosition(0.0, 0.0, 0.0), 0.0, speed, R,
                                          (0.0, 0.0), 0.0, 2, first_turn, dt)
    side = 1.0 if first_turn == "right" else -1.0
    assert (side * pos[:, 1]).max() == pytest.approx(2.0 * R, rel=2e-3)    # first circle
    assert (side * pos[:, 1]).min() == pytest.approx(-2.0 * R, rel=2e-3)   # the other
    assert np.abs(pos[:, 0]).max() == pytest.approx(R, rel=2e-3)
    assert np.hypot(*pos[-1, :2]) < 1e-6 and hdg % 360.0 == pytest.approx(0.0, abs=1e-9)
    assert length == pytest.approx(4 * 2 * np.pi * R)
    rate = np.abs(np.diff(np.unwrap(np.arctan2(vel[:, 1], vel[:, 0])))) / dt
    np.testing.assert_allclose(speed / rate[rate > 0.5 * speed / R], R, rtol=2e-3)
    # The turn reverses at the fix, between the circles.
    signed = np.diff(np.unwrap(np.arctan2(vel[:, 1], vel[:, 0])))
    half = len(signed) // 4
    assert np.sign(signed[half // 2]) == side and np.sign(signed[half + half // 2]) == -side



# =========================================================================
# Raster (#159)
# =========================================================================
def _lines(truth, track_deg, line_m, lat_deg=18.55, lon_deg=-66.7):
    """The raster lines the truth flies: for each, the offsets [m] of its samples across the track
    from the fix, to the right.

    A line is a run of samples on the track's heading or its reverse, once
    the velocity smoothing has passed, within its length along the track.
    """
    from_fix = []
    for L, lam, h in zip(truth.L_b, truth.lambda_b, truth.h_b):
        bearing_deg, dist_m = _rhumb_line(lat_deg, lon_deg, np.degrees(L), np.degrees(lam), h)
        off = np.radians(bearing_deg - track_deg)
        from_fix.append((dist_m * np.cos(off), dist_m * np.sin(off)))
    along, across = np.array(from_fix).T
    hdg = np.degrees(np.arctan2(truth.v_eb_n[:, 1], truth.v_eb_n[:, 0]))
    on = ((np.abs((hdg - track_deg + 90.0) % 180.0 - 90.0) < 1e-3)
          & (along > -200.0) & (along < line_m + 200.0))
    k = np.flatnonzero(on)
    runs = np.split(k, np.flatnonzero(np.diff(k) > 1) + 1)
    return [across[run] for run in runs if np.ptp(along[run]) > 0.5 * line_m]


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
@pytest.mark.parametrize("pattern, track_deg, spacing_m, side", [
    ("track_deg: 76, line_spacing_m: 6000", 76.0, 6000.0, 1.0),           # U-turns
    ("track_deg: 0, line_spacing_m: 1500, first_turn: left", 0.0, 1500.0, -1.0),   # bulbs
    ("track_deg: 200, line_spacing_m: 300", 200.0, 300.0, 1.0),            # tight bulbs
])
def test_raster_lines_are_parallel_and_evenly_spaced(pattern, track_deg, spacing_m, side, tau_i):
    # The turns end on whole steps, which changes their radii, and the
    # truth steps them by forward Euler; the straight across each turn is
    # measured from the truth, so the lines still land on their spacing.
    cfg = _exit_mission(f"{{type: raster, lines: 4, line_length_nm: 3, {pattern}}}", tau_i)
    lines = _lines(build_trajectory_from_config(cfg).truth, track_deg, 3 * 1852.0)
    assert len(lines) == 4
    for k, across in enumerate(lines):
        assert np.ptp(across) < 1.0                                       # parallel
        assert side * across.mean() == pytest.approx(k * spacing_m, abs=1.0)


@pytest.mark.parametrize("spacing_R, bulb", [(3.0, False), (2.05, False), (1.0, True),
                                             (0.2, True)])
def test_a_raster_turns_with_u_turns_or_bulbs(spacing_R, bulb):
    # At the equator, track due north, first turn right: a U-turn is two
    # quarter circles to the right; a bulb first turns left, away from the
    # next line, and reaches further along the track.
    speed, dt, line_m = 100.0, 0.1, 5000.0
    R = speed ** 2 / (9.80665 * np.tan(np.radians(25.0)))
    pos, vel, hdg, _ = _raster(np.zeros(3), _NedPosition(0.0, 0.0, 0.0), 0.0, speed, R, (0.0, 0.0), 0.0,
                               line_m, spacing_R * R, 2, "right", dt)
    rate = np.diff(np.unwrap(np.arctan2(vel[:, 1], vel[:, 0])))
    assert (rate < -1e-9).any() == bulb
    assert hdg % 360.0 == pytest.approx(180.0)
    if bulb:
        cos_alpha = (spacing_R * R - 2.0 * speed * dt + 2.0 * R) / (4.0 * R)
        assert pos[:, 1].min() == pytest.approx(-2.0 * R * (1.0 - cos_alpha), rel=1e-2)
        reach = R + 2.0 * R * np.sqrt(1.0 - cos_alpha ** 2)
    else:
        assert pos[:, 1].min() == pytest.approx(0.0, abs=1e-6)
        reach = R
    assert pos[:, 0].max() == pytest.approx(line_m + reach, rel=1e-3)
    assert pos[-1, 1] == pytest.approx(spacing_R * R, abs=1.0)


def test_a_raster_last_leg_change_holds_until_the_last_line():
    pos, vel, *_ = _pattern_of(_exit_mission(EXITS[-1], 0.1), 0.1)
    climbing = np.flatnonzero(np.abs(vel[:, 2]) > 1e-9)
    assert pos[climbing[0], 2] == pytest.approx(0.0, abs=1e-9)      # level until then
    flown = (np.hypot(vel[climbing[:-1], 0], vel[climbing[:-1], 1]) * 0.1).sum()
    assert flown == pytest.approx(3 * 1852.0, abs=15.0)             # one line, and up to a step
    heading = np.arctan2(vel[climbing, 1], vel[climbing, 0])
    np.testing.assert_allclose(heading, np.pi * np.sign(heading[0]), atol=1e-9)   # due south
    gamma = np.arctan2(vel[climbing, 2], np.hypot(vel[climbing, 0], vel[climbing, 1]))
    np.testing.assert_allclose(gamma, gamma[0], atol=1e-9)


@pytest.mark.parametrize("spacing", ["just_under", "loop"])
def test_a_raster_bulb_too_small_or_too_big_still_flies_its_lines(spacing):
    # Just under the U-turn's spacing, at 1 s, a bulb's turn away would be
    # under half a step and not flown, so the straight across would lean
    # by alpha; it is a U-turn instead. With a coarse step and a slow,
    # tight turn, the margin asks for more than a full loop, which is
    # clipped to alpha 180° rather than failing as NaN.
    speed, dt, line_m = 100.0, 1.0, 5000.0
    if spacing == "just_under":
        R = speed ** 2 / (9.80665 * np.tan(np.radians(25.0)))
        spacing_m = 2.0 * R + 2.0 * speed * dt - 0.5
    else:
        speed, dt = 30.0, 6.0
        R = speed ** 2 / (9.80665 * np.tan(np.radians(60.0)))
        spacing_m = 10.0
    pos, vel, hdg, _ = _raster(np.zeros(3), _NedPosition(0.0, 0.0, 0.0), 0.0, speed, R, (0.0, 0.0), 0.0,
                               line_m, spacing_m, 3, "right", dt)
    assert np.isfinite(pos).all()
    assert np.cos(np.radians(hdg)) == pytest.approx(1.0)        # the third line, due north
    # Every straight, a line or a straight across, is square to the track.
    heading = np.degrees(np.arctan2(vel[:, 1], vel[:, 0]))
    held = np.flatnonzero(np.abs(np.diff(heading)) < 1e-9)
    np.testing.assert_allclose((heading[held] + 45.0) % 90.0, 45.0, atol=1e-9)
    if spacing == "loop":
        return          # a half circle shorter than a step can't hold a spacing
    # The lines land on their spacing, where the truth is: each step's
    # velocity summed, as it steps them.
    east = np.concatenate([[0.0], np.cumsum(vel[:-1, 1]) * dt])
    on_line = np.abs(np.sin(np.radians(heading))) < 1e-9
    k = np.flatnonzero(on_line)
    runs = [r for r in np.split(k, np.flatnonzero(np.diff(k) > 1) + 1)
            if len(r) * dt > 0.5 * line_m / speed]
    assert len(runs) == 3
    for n, run in enumerate(runs):
        assert east[run].mean() == pytest.approx(n * spacing_m, abs=1.0)


# =========================================================================
# Landing approach
SITE = {"lat_deg": 18.49, "lon_deg": -67.145401, "elevation_ft": 237.0, "heading_deg": 72.0}


def _landing_mission(lat_deg, lon_deg, alt_ft, heading_deg, speed_kt=200.0):
    """An airborne start that lands at SITE, straight after it."""
    site = ", ".join(f"{k}: {v}" for k, v in SITE.items())
    return f"""format: 2
start:
  airborne: {{lat_deg: {lat_deg}, lon_deg: {lon_deg}, alt_ft: {alt_ft},
              heading_deg: {heading_deg}, speed_kt: {speed_kt}}}
simulation_time: {{dt_s: 0.1}}
phases:
  - type: landing
    site: {{{site}}}
    approach: {{speed_kt: 140.0}}
    touchdown: {{speed_kt: 125.0}}
    after_touchdown: end
"""


def _centreline(truth):
    """Each sample's distance out along SITE's extended centreline, and to its right [m]."""
    out_deg = SITE["heading_deg"] + 180.0
    along, across = [], []
    for L, lam, h in zip(truth.L_b.tolist(), truth.lambda_b.tolist(), truth.h_b.tolist()):
        bearing, dist = _rhumb_line(SITE["lat_deg"], SITE["lon_deg"],
                                    np.degrees(L), np.degrees(lam), h)
        off = np.radians(bearing - out_deg)
        along.append(dist * np.cos(off))
        across.append(dist * np.sin(off))
    return np.array(along), np.array(across)


def _on_the_centreline(out_m):
    """(lat_deg, lon_deg) of the point out_m out along SITE's extended centreline."""
    lat, lon = SITE["lat_deg"], SITE["lon_deg"]
    out = np.radians(SITE["heading_deg"] + 180.0)
    want = np.array([out_m, 0.0])
    for _ in range(5):
        bearing, dist = _rhumb_line(SITE["lat_deg"], SITE["lon_deg"], lat, lon)
        off = np.radians(bearing) - out
        miss = want - dist * np.array([np.cos(off), np.sin(off)])
        d_N = miss[0] * np.cos(out) - miss[1] * np.sin(out)
        d_E = miss[0] * np.sin(out) + miss[1] * np.cos(out)
        lat += np.degrees(d_N / 6.36e6)
        lon += np.degrees(d_E / (6.38e6 * np.cos(np.radians(lat))))
    return lat, lon


APPROACH_STARTS = {
    "from the north, heading south": (18.70, -67.15, 3000.0, 180.0),
    "from the east, heading away": (18.50, -66.90, 2000.0, 80.0),
    "from far off, high": (18.90, -66.70, 8000.0, 225.0),
    "too high for the way in": (18.46, -67.33, 9000.0, 80.0),
    "from below, climbing to the FAF": (18.40, -67.40, 1000.0, 30.0),
    # Turns onto the centreline of under half a step at 1 s
    "on the centreline, a little off its heading": (*_on_the_centreline(9.0 * 1852.0), 2000.0,
                                                   SITE["heading_deg"] + 0.3),
}


@pytest.mark.parametrize("tau_i", [0.1, 0.3, 1.0, 1.5])
@pytest.mark.parametrize("alt_ft, lon", [
    (3000, 0.10),                 # a descent to the final approach fix
    (1642.1785963, 0.163229553),  # already at its height, 400 m before it
    (1650, 0.163229553),          # a shallow descent over those 400 m
    (1675, 0.163229553),          # needs a short level entry, not all four seconds
])
def test_waypoint_before_a_straight_approach(tau_i, alt_ft, lon):
    # The approach must neither pull the waypoint off altitude nor turn back
    # to join the centreline when already on it with room to fly straight in.
    cfg = read_mission_text(f"""format: 2
start:
  airborne: {{lat_deg: 0.0, lon_deg: 0.0, alt_ft: {alt_ft}, heading_deg: 90.0, speed_kt: 140}}
simulation_time: {{dt_s: {tau_i}}}
phases:
  - {{type: waypoint, lat_deg: 0.0, lon_deg: {lon}, alt_ft: {alt_ft}}}
  - type: landing
    site: {{lat_deg: 0.0, lon_deg: 0.25, elevation_ft: 0, heading_deg: 90}}
    approach: {{speed_kt: 140}}
    touchdown: {{speed_kt: 125}}
    after_touchdown: end
""")
    truth = build_trajectory_from_config(cfg, tau_i=tau_i).truth
    _check_arrivals(cfg["phases"], truth)
    assert np.all(np.diff(truth.lambda_b) > 0)
    # Crosses the threshold at 50 ft and touches down 400 m past it at runway elevation.
    lon_deg = np.degrees(truth.lambda_b)
    k_th = int(np.argmax(lon_deg >= 0.25))
    f = (0.25 - lon_deg[k_th - 1]) / (lon_deg[k_th] - lon_deg[k_th - 1])
    assert truth.h_b[k_th - 1] + f * (truth.h_b[k_th] - truth.h_b[k_th - 1]) == \
        pytest.approx(50 * FT, abs=1.0)
    assert truth.h_b[-1] == pytest.approx(0.0, abs=0.1)


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
@pytest.mark.parametrize("start", APPROACH_STARTS)
def test_an_approach_joins_the_centreline_and_flies_the_glide_path(start, tau_i):
    truth = build_trajectory_from_config(
        read_mission_text(_landing_mission(*APPROACH_STARTS[start])), tau_i=tau_i).truth
    along, across = _centreline(truth)
    final_m, tch_m = 5.0 * 1852.0, 50.0 * FT
    h_threshold = SITE["elevation_ft"] * FT + tch_m
    heading = np.degrees(np.arctan2(truth.v_eb_n[:, 1], truth.v_eb_n[:, 0]))
    off_heading = np.abs((heading - SITE["heading_deg"] + 180.0) % 360.0 - 180.0) > 0.05
    joined = len(heading) - np.argmax(off_heading[::-1])      # the last turn has ended
    assert along[joined] > final_m + 1000.0                    # before the FAF
    # On the centreline once the smoothing of the turn has passed
    settled = joined + round(10.0 / tau_i)
    assert np.abs(across[settled:]).max() < 10.0
    # At the glide path's altitude at the FAF, then down it at 3°
    k_faf = settled + np.argmin(np.abs(along[settled:] - final_m))
    assert truth.h_b[k_faf] == pytest.approx(h_threshold + final_m * np.tan(np.radians(3.0)),
                                             abs=5.0)
    glide = slice(k_faf + round(20.0 / tau_i), None)
    slope = np.polyfit(along[glide], truth.h_b[glide], 1)[0]
    assert np.degrees(np.arctan(slope)) == pytest.approx(3.0, abs=0.05)
    # Crossing the threshold at the threshold crossing height, at the approach speed
    k_th = k_faf + np.argmax(along[k_faf:] <= 0.0)              # the first sample past it
    f = along[k_th - 1] / (along[k_th - 1] - along[k_th])
    assert abs(across[k_th]) < 1.0
    assert truth.h_b[k_th - 1] + f * (truth.h_b[k_th] - truth.h_b[k_th - 1]) == \
        pytest.approx(h_threshold, abs=0.5)
    assert np.linalg.norm(truth.v_eb_n[k_th - 1]) == pytest.approx(140.0 * KT, rel=1e-3)
    # Touching down at the aim point, at the site elevation and the
    # touchdown speed, sinking gently
    assert np.hypot(along[-1] + 400.0, across[-1]) < 1.0
    assert truth.h_b[-1] == pytest.approx(SITE["elevation_ft"] * FT, abs=0.1)
    assert truth.h_b.min() > SITE["elevation_ft"] * FT - 0.1
    assert np.linalg.norm(truth.v_eb_n[-1]) == pytest.approx(125.0 * KT, rel=1e-3)
    assert 1.5 * FT < truth.v_eb_n[-1, 2] < 2.5 * FT
    # No steeper than defaults.max_descent_angle_deg on the way to the FAF
    v_h = np.hypot(truth.v_eb_n[:, 0], truth.v_eb_n[:, 1])
    assert np.degrees(np.arctan2(truth.v_eb_n[:k_faf, 2], v_h[:k_faf])).max() < 6.0 + 1e-6
    # nor than max_climb_angle_deg, and never slowing below the approach speed
    assert np.degrees(np.arctan2(-truth.v_eb_n[:k_faf, 2], v_h[:k_faf])).max() < 15.0 + 1e-6
    assert np.linalg.norm(truth.v_eb_n[:k_th], axis=1).min() > 0.98 * 140.0 * KT


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
def test_an_approach_from_on_the_centreline_flies_straight_in(tau_i):
    # 7 NM out, inside the two turn radii a join needs beyond the FAF
    lat, lon = _on_the_centreline(7.0 * 1852.0)
    truth = build_trajectory_from_config(
        read_mission_text(_landing_mission(lat, lon, 2000.0, SITE["heading_deg"])),
        tau_i=tau_i).truth
    _, across = _centreline(truth)
    heading = np.degrees(np.arctan2(truth.v_eb_n[:, 1], truth.v_eb_n[:, 0]))
    assert np.abs(across).max() < 10.0
    assert np.abs(heading - SITE["heading_deg"]).max() < 0.1


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
def test_an_approach_slightly_off_the_centreline_just_before_the_faf_flies_straight_on(tau_i):
    # 5 m to the side, 300 m before the FAF: no room for an S-turn, but no
    # circle either. The airborne start flies 4 sigma + 3 steps of smoothing first.
    lead_in_m = (4 * max(1, int(2.0 / tau_i)) + 3) * tau_i * 200.0 * KT
    lat, lon = _on_the_centreline(5.0 * 1852.0 + 300.0 + lead_in_m)
    lat += np.degrees(5.0 * np.cos(np.radians(SITE["heading_deg"] + 90.0)) / 6.36e6)
    lon += np.degrees(5.0 * np.sin(np.radians(SITE["heading_deg"] + 90.0))
                      / (6.38e6 * np.cos(np.radians(lat))))
    truth = build_trajectory_from_config(
        read_mission_text(_landing_mission(lat, lon, 1900.0, SITE["heading_deg"])),
        tau_i=tau_i).truth
    heading = np.degrees(np.arctan2(truth.v_eb_n[:, 1], truth.v_eb_n[:, 0]))
    assert np.abs(heading - SITE["heading_deg"]).max() < 0.1
    assert truth.t[-1] < (5.0 * 1852.0 + 300.0 + 400.0 + lead_in_m) / (140.0 * KT)


def test_a_turn_of_under_half_a_step_can_take_one():
    # 0.1° at 100 m/s on a 2 km radius is 3.5 m of arc, under half of a 10 m step
    pos, vel, exit_hdg = _turn(np.zeros(3), 90.0, None, 100.0, 0.0, 2000.0, 0.1, delta_deg=0.1)
    assert len(pos) == 1 and exit_hdg == pytest.approx(90.0)
    pos, vel, exit_hdg = _turn(np.zeros(3), 90.0, None, 100.0, 0.0, 2000.0, 0.1,
                               delta_deg=0.1, min_steps=1)
    assert len(pos) == 2 and exit_hdg == pytest.approx(90.1)
    # Changing speed, it is flown at speed too, on a wider circle
    pos, vel, exit_hdg = _changing(np.zeros(3), 90.0, 100.0, 90.0, 0.0, 2000.0, 0.1,
                                   delta_deg=-0.1)
    assert len(pos) == 1
    pos, vel, exit_hdg = _changing(np.zeros(3), 90.0, 100.0, 90.0, -0.1, 2000.0, 0.1,
                                   delta_deg=-0.1, min_steps=1)
    assert len(pos) == 2 and exit_hdg == pytest.approx(89.9)
    assert np.linalg.norm(vel[0]) == pytest.approx(95.0, rel=1e-3)   # the step's mean speed
    assert np.linalg.norm(vel[-1]) == pytest.approx(90.0, rel=1e-3)
    assert pos[-1, 2] == pytest.approx(-0.1)


def _flare_mission(glide_deg, tch_ft, speed_app_kt, speed_td_kt, distance_m):
    """An airborne start straight in to SITE, on the centreline 9 NM out, with a given flare."""
    lat, lon = _on_the_centreline(9.0 * 1852.0)
    site = ", ".join(f"{k}: {v}" for k, v in SITE.items())
    return f"""format: 2
start:
  airborne: {{lat_deg: {lat}, lon_deg: {lon}, alt_ft: 2500,
              heading_deg: {SITE["heading_deg"]}, speed_kt: {speed_app_kt}}}
simulation_time: {{dt_s: 1.0}}
phases:
  - type: landing
    site: {{{site}}}
    approach: {{glide_path_deg: {glide_deg}, speed_kt: {speed_app_kt},
               threshold_crossing_height_ft: {tch_ft}}}
    touchdown: {{distance_m: {distance_m}, speed_kt: {speed_td_kt}}}
    after_touchdown: end
"""


FLARES = {
    # At 1 s, too few whole steps of a steady ramp: it would end rising, or
    # start before the threshold.
    "at a constant speed": (3.0, 50.0, 140.0, 140.0, 365.0),
    "short and slow": (3.0, 50.0, 100.0, 90.0, 318.0),
    "long, at the far end": (3.2, 55.0, 140.0, 125.0, 512.0),
    # The ends of the distances that fit
    "the nearest that fits": (3.0, 50.0, 140.0, 125.0, 353.0),
    "the farthest that fits": (3.0, 50.0, 140.0, 125.0, 492.0),
}


@pytest.mark.parametrize("flare", FLARES)
def test_a_flare_at_a_coarse_step_starts_past_the_threshold_and_sinks_to_touchdown(flare):
    glide_deg, tch_ft, _, speed_td_kt, distance_m = FLARES[flare]
    truth = build_trajectory_from_config(
        read_mission_text(_flare_mission(*FLARES[flare])), tau_i=1.0).truth
    along, across = _centreline(truth)
    h_runway = SITE["elevation_ft"] * FT
    assert np.hypot(along[-1] + distance_m, across[-1]) < 1.0
    assert truth.h_b[-1] == pytest.approx(h_runway, abs=0.1)
    assert truth.h_b.min() > h_runway - 0.1
    assert truth.v_eb_n[-1, 2] > 0.0                            # still sinking
    assert np.linalg.norm(truth.v_eb_n[-1]) == pytest.approx(speed_td_kt * KT, rel=1e-3)
    # Down the glide path up to the threshold: no flare starts before it
    before = (along > 0.0) & (along < 2000.0)
    v_h = np.hypot(truth.v_eb_n[before, 0], truth.v_eb_n[before, 1])
    assert np.abs(truth.v_eb_n[before, 2] / v_h
                  - np.tan(np.radians(glide_deg))).max() < 1e-4


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
def test_pitch_flows_into_the_flare_where_the_smoothing_stops(tau_i):
    truth = build_trajectory_from_config(
        read_mission_text(_landing_mission(*APPROACH_STARTS["from the north, heading south"])),
        tau_i=tau_i).truth
    last = slice(-round(60.0 / tau_i), None)
    pitch = np.degrees(truth.euler_nb[last, 1])
    q = np.degrees(truth.omega_ib_b[last, 1])
    assert np.abs(np.degrees(truth.euler_nb[last, 0])).max() < 0.01  # no roll
    assert np.abs(np.diff(pitch)).max() < 0.7 * tau_i + 0.01         # under 0.7°/s
    assert np.abs(q).max() < 0.7
    assert np.abs(np.diff(q)).max() < 0.35                          # no jump in its rate
    assert truth.f_ib_b[last, 0].min() > -3.0                        # no spike in the slowing


def _runway_mission(after, then="", tau_i=0.1, decel=""):
    """Straight in to SITE from the centreline 9 NM out, then `after` touchdown and `then`."""
    lat, lon = _on_the_centreline(9.0 * 1852.0)
    site = ", ".join(f"{k}: {v}" for k, v in SITE.items())
    return f"""format: 2
start:
  airborne: {{lat_deg: {lat}, lon_deg: {lon}, alt_ft: 2500,
              heading_deg: {SITE["heading_deg"]}, speed_kt: 140}}
simulation_time: {{dt_s: {tau_i}}}
phases:
  - type: landing
    site: {{{site}}}
    approach: {{speed_kt: 140.0}}
    touchdown: {{speed_kt: 125.0}}
    after_touchdown: {after}
{decel}{then}"""


def _touchdown_sample(truth):
    """The first sample on the runway: SITE's elevation, sinking no more."""
    on = np.abs(truth.h_b - SITE["elevation_ft"] * FT) < 1e-3
    return int(np.argmax(on))


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
@pytest.mark.parametrize("decel", [2.0, 1.5])
def test_a_landing_that_stops_rolls_out_on_the_runway_heading(tau_i, decel):
    text = _runway_mission("stop", tau_i=tau_i,
                           decel="" if decel == 2.0 else f"    rollout_decel_mps2: {decel}\n")
    truth = build_trajectory_from_config(read_mission_text(text), tau_i=tau_i).truth
    k = _touchdown_sample(truth)
    along, across = _centreline(truth)
    assert along[k] == pytest.approx(-400.0, abs=1.0)
    v_td = np.linalg.norm(truth.v_eb_n[k])
    # On the runway, on its heading, slowing steadily to a stop
    roll = slice(k, None)
    assert np.abs(truth.h_b[roll] - SITE["elevation_ft"] * FT).max() < 1e-6
    assert np.abs(across[roll]).max() < 1.0
    heading = np.degrees(truth.euler_nb[roll, 2]) % 360.0
    assert np.abs(heading - SITE["heading_deg"]).max() < 0.01
    assert np.abs(np.degrees(truth.euler_nb[roll, :2])).max() < 1e-6     # level, no roll
    speed = np.linalg.norm(truth.v_eb_n[roll], axis=1)
    assert speed[-1] == 0.0
    assert np.diff(speed).max() <= 0.0
    assert (speed[0] - speed[-1]) / (truth.t[-1] - truth.t[k]) == pytest.approx(decel, rel=0.03)
    # v^2 / 2a, and half a step: the truth steps each speed forward. The
    # deceleration is trimmed to stop on a whole step.
    assert along[k] - along[-1] == pytest.approx(v_td ** 2 / (2.0 * decel) + 0.5 * v_td * tau_i,
                                                 rel=0.005)


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
def test_a_touch_and_go_rolls_then_takes_off_on_the_runway_heading(tau_i):
    then = ("  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}\n"
            "  - {type: climb, pitch_deg: 8, speed_kt: 160, to_altitude_ft: 2000}\n")
    truth = build_trajectory_from_config(
        read_mission_text(_runway_mission("touch_and_go", then, tau_i)), tau_i=tau_i).truth
    k = _touchdown_sample(truth)
    h_runway = SITE["elevation_ft"] * FT
    # A brief roll at the touchdown speed, about 8 s, then the takeoff;
    # its smoothing starts the climb a little before the roll ends.
    rolling = k + int(np.argmax(truth.h_b[k:] > h_runway + 1e-3))
    assert 2.0 <= truth.t[rolling] - truth.t[k] < 12.0
    speed = np.linalg.norm(truth.v_eb_n[k:rolling], axis=1)
    assert speed == pytest.approx(125.0 * KT, rel=1e-3)
    _, across = _centreline(truth)
    heading = np.degrees(truth.euler_nb[k:, 2]) % 360.0
    assert np.abs(heading - SITE["heading_deg"]).max() < 0.01
    assert np.abs(across[k:]).max() < 1.0
    assert truth.h_b[-1] == pytest.approx(2000.0 * FT, abs=1.0)
    # Smoothed again after the roll: the takeoff pitches up gently
    pitch_rate = np.abs(np.diff(np.degrees(truth.euler_nb[k:, 1]))) / tau_i
    assert pitch_rate.max() < 2.0


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
def test_a_stop_and_go_rolls_again_from_where_it_stopped(tau_i):
    then = ("  - {type: ground_roll, run_length_m: 1200, speed_final_kt: 140}\n"
            "  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}\n")
    truth = build_trajectory_from_config(
        read_mission_text(_runway_mission("stop", then, tau_i)), tau_i=tau_i).truth
    along, across = _centreline(truth)
    speed = np.linalg.norm(truth.v_eb_n, axis=1)
    k = _touchdown_sample(truth)
    stop = k + int(np.argmin(speed[k:]))
    assert speed[stop] == 0.0
    # At rest, then off again along the runway, from where it stopped; the
    # smoothing of the ground roll starts it moving gently
    assert np.all(speed[stop:stop + round(2.0 / tau_i)] < 0.01)
    assert np.abs(across[k:]).max() < 1.0
    heading = np.degrees(truth.euler_nb[k:, 2]) % 360.0
    assert np.abs(heading - SITE["heading_deg"]).max() < 0.01
    # The ground roll and takeoff fly as they do from a start on the
    # ground there, after a wait at rest
    site = ", ".join(f"{key}: {v}" for key, v in SITE.items())
    from_start = build_trajectory_from_config(read_mission_text(
        f"format: 2\nstart:\n  on_ground: {{{site}}}\nsimulation_time: {{dt_s: {tau_i}}}\n"
        "phases:\n" + then), tau_i=tau_i).truth
    along_0, _ = _centreline(from_start)
    h_up = SITE["elevation_ft"] * FT + 1.0
    up = stop + int(np.argmax(truth.h_b[stop:] > h_up))
    up_0 = int(np.argmax(from_start.h_b > h_up))
    assert along[stop] - along[up] == pytest.approx(along_0[0] - along_0[up_0], abs=0.01)
    wait = (4 * max(1, int(2.0 / tau_i)) + 1) * tau_i
    assert truth.t[up] - truth.t[stop] == pytest.approx(from_start.t[up_0] + wait)


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
def test_a_landing_that_ends_ends_at_touchdown(tau_i):
    truth = build_trajectory_from_config(
        read_mission_text(_runway_mission("end", tau_i=tau_i)), tau_i=tau_i).truth
    along, _ = _centreline(truth)
    assert _touchdown_sample(truth) == len(truth.t) - 1
    assert along[-1] == pytest.approx(-400.0, abs=1.0)
    assert np.linalg.norm(truth.v_eb_n[-1]) == pytest.approx(125.0 * KT, rel=1e-3)


# A sortie with each kind of landing, both on a runway from the table and at
# a site: a touch and go on TJBQ 08, a full stop there, a stop-and-go, and a
# landing at a field that ends the mission. Each touchdown's aim point:
# (lat_deg, lon_deg, heading_deg, elevation_ft) and the distance past it.
SORTIE = """format: 2
start:
  airborne: {lat_deg: 18.6, lon_deg: -67.3, alt_ft: 3000, heading_deg: 90, speed_kt: 180}
simulation_time: {dt_s: 0.1}
phases:
  - type: landing
    runway: {airport: TJBQ, runway: "08"}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 125}
    after_touchdown: touch_and_go
  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}
  - {type: climb, pitch_deg: 8, speed_kt: 180, to_altitude_ft: 3000}
  - type: landing
    runway: {airport: TJBQ, runway: "08"}
    approach: {speed_kt: 140}
    touchdown: {distance_m: 450, speed_kt: 125}
    rollout_decel_mps2: 1.5
  - {type: ground_roll, run_length_m: 1500, speed_final_kt: 150}
  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}
  - type: landing
    site: {lat_deg: 18.49, lon_deg: -67.13, elevation_ft: 237, heading_deg: 80}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 120}
    after_touchdown: end
"""


def _sortie_aim_points():
    from ins_sim.config.runways import find_runway
    end = find_runway("TJBQ", "08")
    tjbq = (end.lat_deg, end.lon_deg, end.heading_deg, end.elevation_ft)
    return [(tjbq, 400.0), (tjbq, 450.0), ((18.49, -67.13, 80.0, 237.0), 400.0)]


_SORTIES = {}


def _sortie(tau_i):
    """The SORTIE's truth at tau_i, built once."""
    if tau_i not in _SORTIES:
        _SORTIES[tau_i] = build_trajectory_from_config(read_mission_text(SORTIE),
                                                       tau_i=tau_i).truth
    return _SORTIES[tau_i]


def _on_runways(truth):
    """The samples on a runway (all three are at 237 ft), and each touchdown's first one."""
    on = np.abs(truth.h_b - 237.0 * FT) < 1e-3
    return on, np.flatnonzero(on[1:] & ~on[:-1]) + 1


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
def test_every_landing_touches_down_on_its_aim_point(tau_i):
    truth = _sortie(tau_i)
    _, touchdowns = _on_runways(truth)
    assert len(touchdowns) == 3
    for k, ((lat, lon, hdg, elev_ft), distance_m) in zip(touchdowns, _sortie_aim_points()):
        bearing, dist = _rhumb_line(lat, lon, np.degrees(truth.L_b[k]),
                                    np.degrees(truth.lambda_b[k]))
        off = np.radians(bearing - hdg)
        assert dist * np.cos(off) == pytest.approx(distance_m, abs=0.05)
        assert dist * np.sin(off) == pytest.approx(0.0, abs=0.01)
        assert truth.h_b[k] == pytest.approx(elev_ft * FT, abs=1e-6)
    # Never below the runways
    assert truth.h_b.min() > 237.0 * FT - 1e-6


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
def test_landings_give_finite_imu_outputs_and_no_rates_on_the_runway(tau_i):
    truth = _sortie(tau_i)
    assert np.isfinite(truth.f_ib_b).all() and np.isfinite(truth.omega_ib_b).all()
    on, touchdowns = _on_runways(truth)
    rate_dps = np.degrees(truth.omega_ib_b)
    # omega_ib_b[k] is the rotation from sample k to k+1, so touching down
    # is in the sample before the first on the runway. The nose comes up a
    # step to level; it neither rolls nor yaws.
    assert np.abs(rate_dps[touchdowns - 1][:, [0, 2]]).max() < 0.01
    assert (rate_dps[touchdowns[:2] - 1, 1] > 0.5).all()
    # On the runway, rolling, stopped or at rest, the gyros read only the
    # Earth's rate and the transport rate: no heading or roll spikes. The
    # last sample, where the mission ends at touchdown, repeats the flare's
    # last step.
    after = on.copy()
    after[-1] = False
    assert np.abs(rate_dps[after]).max() < 0.01
    assert np.abs(truth.euler_nb[on, 0]).max() < 1e-9
    for k, ((_, _, hdg, _), _) in zip(touchdowns, _sortie_aim_points()):
        runway = on[k:].argmin() if not on[k:].all() else len(on) - k
        heading = np.degrees(truth.euler_nb[k:k + runway, 2]) % 360.0
        assert np.abs(heading - hdg).max() < 0.01
    assert (np.linalg.norm(truth.v_eb_n[on], axis=1) < 0.01).any()      # it stopped


@pytest.mark.parametrize("tau_i", [0.1, 1.0])
def test_a_sortie_with_landings_passes_the_zero_noise_round_trip(tau_i):
    from tools.validation_scenarios import navigate
    truth = _sortie(tau_i)
    run = navigate(truth, baro=False)
    assert np.linalg.norm(run.nav.r_lb_l - truth.r_lb_l, axis=1).max() < 1e-6
    assert np.abs(run.delta_psi_nb_n).max() < 1e-9
