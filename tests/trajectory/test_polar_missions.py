"""Missions flown in wander axes: at and across the poles, and as in NED away from them."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

from ins_sim.config import default_trajectory_path
from ins_sim.config.checks import ConfigError, read_mission_text
from ins_sim.config.mission import build, mission_from_dict, validate
from ins_sim.config.runways import find_runway
from ins_sim.core.wander import wander_matrix
from ins_sim.navigation.strapdown import NavState, strapdown_navgrade
from ins_sim.trajectory.great_circle import follow_great_circle
from ins_sim.trajectory.kinematics import (_ecef, _fly_phases, _start_position, _straight,
                                           build_trajectory, build_trajectory_from_config)
from ins_sim.trajectory.preview import leg_summary, preview_track

FT = 0.3048


def _read(phases, lat, lon, heading, path="great_circle", dt=0.1):
    return read_mission_text(f"""format: 2
start: {{airborne: {{lat_deg: {lat}, lon_deg: {lon}, alt_ft: 10000, heading_deg: {heading}, speed_kt: 220}}}}
defaults: {{path: {path}}}
simulation_time: {{dt_s: {dt}}}
phases:
{phases}""", nav_frame="wander")


@pytest.mark.parametrize("lat", [18.0, 89.9, 90.0, -90.0])
@pytest.mark.parametrize("away_m", [0.0, 1e-5, 1.0, 25e3])
def test_a_course_is_the_true_one_at_its_point_from_any_distance(lat, away_m):
    # A straight flight that reaches the point on a true course of 65°. A hair
    # before it, the direction to the point is lost, but the course isn't.
    L_b, lambda_b, psi = follow_great_circle(lat, 30.0, 245.0, [25e3])
    here = _start_position("wander", np.degrees(L_b[0]), np.degrees(lambda_b[0]), 0.0)
    heading = np.degrees(psi[0]) + 180.0
    _, distance = here.line_to((lat, 30.0))
    _, vel = _straight(np.zeros(3), heading, distance - away_m, 100.0, 0.1)
    here = here.advance(vel, 0.1)
    assert (here.course_at((lat, 30.0), 40.0) - heading + 180.0) % 360.0 - 180.0 == (
        pytest.approx(-25.0, abs=1e-6))


def _waypoint(lat, lon, more=""):
    return f"  - {{type: waypoint, lat_deg: {lat}, lon_deg: {lon}, alt_ft: 10000{more}}}\n"


def _fly(cfg, **options):
    return build_trajectory_from_config(cfg, nav_frame="wander", **options).truth


def _from(truth, lat, lon, course, h_b):
    """The truth's position from a point [m]: along a course there, to its right, and down."""
    axes = wander_matrix(np.radians(lat), np.radians(lon), np.radians(course))
    return (_ecef(-truth.C_e_w[:, 2], truth.h_b) - _ecef(-axes[2], h_b)) @ axes.T


def _off_track(points, track):
    """The greatest distance from points to a track, a line through its own points [m]."""
    a, d = track[:-1], np.diff(track, axis=0)
    d, a = d[(d != 0).any(axis=1)], a[(d != 0).any(axis=1)]
    worst = 0.0
    for p in points[::20]:
        s = np.clip(((p - a) * d).sum(axis=1) / (d * d).sum(axis=1), 0.0, 1.0)
        worst = max(worst, np.linalg.norm(p - a - s[:, None] * d, axis=1).min())
    return worst


def _pattern_track(pattern, lat, lon=30.0, course=40.0):
    """A pattern's track from its fix, along and across its course, reached 25° off it."""
    L_b, lambda_b, psi = follow_great_circle(lat, lon, course + 205.0, [25e3])
    lon0 = (np.degrees(lambda_b[0]) + 180.0) % 360.0 - 180.0
    cfg = _read(_waypoint(lat, lon, f", pattern: {{{pattern}}}"), np.degrees(L_b[0]), lon0,
                np.degrees(psi[0]) + 180.0)
    truth = _fly(cfg)
    (_, first, last), = _fly_phases(cfg, 0.1, "wander").patterns
    return _from(truth, lat, lon, course, 10000 * FT)[first:last + 1, :2]


@pytest.mark.parametrize("pattern", [
    "type: orbit, turns: 1",
    "type: racetrack, laps: 1, inbound_course_deg: 40",
    "type: figure_eight, loops: 1, axis_deg: 40",
    "type: raster, lines: 3, line_length_nm: 3, line_spacing_m: 1500, track_deg: 40"])
def test_a_pattern_keeps_its_shape_near_a_pole(pattern):
    far = _pattern_track(pattern, 18.0)
    for lat in (89.9, 90.0, -90.0):
        near = _pattern_track(pattern, lat)
        assert len(near) == len(far)
        assert np.linalg.norm(near - far, axis=1).max() < 0.1


@pytest.mark.parametrize("pole", [90, -90])
def test_a_mission_starts_at_a_pole_crosses_it_and_holds_over_it(pole):
    side = np.sign(pole)
    cfg = _read(_waypoint(88.5 * side, 100)
                + _waypoint(pole, 0, ", pattern: {type: racetrack, laps: 2, inbound_course_deg: 0}")
                + _waypoint(89 * side, -80), pole, 20, 0)
    truth = _fly(cfg)
    assert truth.nav_frame == "wander" and truth.L_b[0] == np.radians(pole)
    # Heading 0 at the pole is along the meridian of `lon_deg`: at the South
    # Pole away along it, at the North Pole on across, along the one opposite
    way = np.degrees(truth.lambda_b[20]) % 360.0
    assert way == pytest.approx(200.0 if pole > 0 else 20.0, abs=1e-3)
    from_pole = np.cos(truth.L_b) * 6.4e6
    (_, first, last), = _fly_phases(cfg, 0.1, "wander").patterns
    assert from_pole[first] < 50.0 and from_pole[last] < 50.0     # corners are rounded
    assert np.hypot(*_from(truth, 89 * side, -80, 0, 10000 * FT)[-1, :2]) < 0.1
    # A coordinated turn's load at most, and no jolt over the pole
    load = np.linalg.norm(truth.f_ib_b, axis=1) / truth.g
    assert np.degrees(np.abs(truth.euler_wb[:, 0])).max() < 25.5
    assert 0.99 < load.min() and load.max() < 1.12
    # A perfect IMU takes the navigator along it
    start = NavState(truth.L_b[0], truth.lambda_b[0], truth.h_b[0], truth.v_eb_n[0],
                     truth.C_b_n[0].as_quat())
    nav = strapdown_navgrade(truth.omega_ib_b, truth.f_ib_b, start, truth.tau_i,
                             nav_frame="wander")
    assert np.abs(nav.C_e_w - truth.C_e_w).max() * 6.4e6 < 1e-3
    assert (truth.C_b_w.inv() * Rot.from_quat(nav.q_b_w)).magnitude().max() < 1e-9


def test_a_leg_crosses_the_pole():
    truth = _fly(_read(_waypoint(89, 180), 89, 0, 0))
    assert np.cos(truth.L_b).min() * 6.4e6 < 6.0
    assert np.hypot(*_from(truth, 89, 180, 0, 10000 * FT)[-1, :2]) < 1e-2
    assert np.degrees(np.abs(truth.euler_wb[:, :2])).max() < 1e-3           # wings level


SOUTH_POLE = """format: 2
start: {on_ground: {runway: {airport: NZSP, runway: 20T}}}
simulation_time: {dt_s: 0.1}
phases:
  - {type: ground_roll, run_length_m: 1800, speed_final_kt: 140}
  - {type: takeoff, pitch_deg: 8, speed_kt: 180, duration_s: 20}
  - {type: climb, pitch_deg: 6, speed_kt: 200, to_altitude_ft: 13000}
  - {type: waypoint, lat_deg: -89.7, lon_deg: 90, alt_ft: 13000}
  - {type: landing, runway: {airport: NZSP, runway: 20T}, approach: {speed_kt: 140}, touchdown: {speed_kt: 125}}
"""


def test_a_mission_takes_off_from_the_south_pole_station_and_lands_back_on_it():
    truth = _fly(read_mission_text(SOUTH_POLE, nav_frame="wander"))
    end = find_runway("NZSP", "20T")
    along, across, down = _from(truth, end.lat_deg, end.lon_deg, end.heading_deg,
                                end.elevation_ft * FT).T
    # The roll follows the runway, which its other end is on
    rolled = np.flatnonzero(along > 1800.0)[0]
    assert np.abs(across[:rolled]).max() < 0.1
    other = find_runway("NZSP", "02T")
    axes = wander_matrix(*np.radians([end.lat_deg, end.lon_deg, end.heading_deg]))
    up = -wander_matrix(*np.radians([other.lat_deg, other.lon_deg]), 0.0)[2]
    x, y, _ = axes @ (_ecef(up, 0.0) - _ecef(-axes[2], 0.0))
    assert x == pytest.approx(3677.0, abs=5.0) and abs(y) < 3.0
    # It touches down on the centreline, 400 m in, and stops on it
    touchdown = np.flatnonzero(truth.v_eb_w[:, 2] > 0.05)[-1] + 1
    assert along[touchdown] == pytest.approx(400.0, abs=0.5)
    assert abs(across[touchdown]) < 0.1 and abs(down[touchdown]) < 0.1
    assert np.abs(across[touchdown:]).max() < 0.2 and not truth.v_eb_w[-1].any()
    # The gate is where the glide path is 200 ft up
    gate, = truth.landings
    k = round(gate.t / truth.tau_i)
    assert -down[k] == pytest.approx(200 * FT, abs=0.5) and abs(across[k]) < 0.5
    # The final's heading at the gate, where North isn't the runway's
    at = int(round(gate.t / truth.tau_i))
    assert gate.heading == pytest.approx(truth.euler_nb[at, 2] % (2.0 * np.pi), abs=2e-3)


def _apart(phases, lat, path, heading=60):
    """How far apart the two frames' tracks of a mission get, and their ends [m]."""
    cfg = _read(phases, lat, -150, heading, path, dt=0.5)
    ned, wander = (build_trajectory_from_config(cfg, nav_frame=f).truth for f in ("ned", "wander"))
    ned.C_e_w = wander_matrix(ned.L_b, ned.lambda_b, 0.0)
    a, b = (_from(truth, lat, -150, 0, 10000 * FT) for truth in (ned, wander))
    return _off_track(b, a), np.linalg.norm(a[-1] - b[-1])


@pytest.mark.parametrize("path", ["rhumb", "great_circle"])
def test_a_leg_is_the_same_in_both_frames(path):
    off, ends = _apart(_waypoint(67, -140), 65, path)       # 510 km
    assert off < 2.0 and ends < 5.0


def test_a_pattern_in_ned_is_distorted_as_the_meridians_converge():
    # The NED axes turn under the aircraft at v tan(L) / R, which bends its
    # turns and legs a little. Wander axes don't, so the two differ by that.
    off = {}
    for lat in (5, 20, 65):
        off[lat], _ = _apart(_waypoint(lat + 0.3, -150, ", pattern: {type: racetrack, laps: 1, "
                                       "inbound_course_deg: 0}"), lat, "rhumb", heading=0)
    assert off[5] < 2.0 and off[65] < 40.0
    for lat in (5, 20):
        assert off[lat] / off[65] == pytest.approx(
            np.tan(np.radians(lat + 0.3)) / np.tan(np.radians(65.3)), rel=0.2)


def test_the_packaged_mission_ends_where_it_does_in_ned():
    path = str(default_trajectory_path())
    ned, wander = (build_trajectory(path, tau_i=1.0, nav_frame=f).truth for f in ("ned", "wander"))
    assert np.hypot(ned.L_b[-1] - wander.L_b[-1],
                    ned.lambda_b[-1] - wander.lambda_b[-1]) * 6.4e6 < 2.0
    assert ned.nav_frame == "ned" and ned.C_e_w is None
    fine = build_trajectory(path, tau_i=1.0, oversample=2, nav_frame="wander").truth
    assert fine.oversample == 2 and fine.nav_frame == "wander"


def test_the_preview_is_the_truth_over_a_pole():
    cfg = _read(_waypoint(90, 0, ", pattern: {type: orbit, turns: 1}"), 89.8, 50, 0, dt=0.5)
    mission = mission_from_dict(cfg)
    validate(mission, nav_frame="wander")
    truth = build(mission, nav_frame="wander").truth
    track = preview_track(mission, dt=0.5, nav_frame="wander")
    np.testing.assert_array_equal(track.L_b, truth.L_b)
    np.testing.assert_array_equal(track.lambda_b, truth.lambda_b)
    np.testing.assert_array_equal(track.h_b, truth.h_b)
    assert leg_summary(mission, nav_frame="wander") == track.summary


def test_a_rhumb_line_too_close_to_a_pole_is_an_error():
    cfg = _read(_waypoint(89.98, 170), 89.98, 0, 80, "rhumb")
    with pytest.raises(ConfigError, match="waypoint 1: the rhumb line .*path: great_circle"):
        _fly(cfg)
    # Along a parallel it is a turn round the pole, as wide as this one can be
    truth = _fly(_read(_waypoint(89.8, 90), 89.8, 0, 90, "rhumb"))
    assert np.degrees(truth.L_b).min() > 89.79 and np.degrees(truth.L_b).max() < 89.81


@pytest.mark.parametrize("path", ["rhumb", "great_circle"])
def test_a_leg_can_end_at_a_pole_on_either_path(path):
    truth = _fly(_read(_waypoint(90, 0), 89.5, 60, 0, path))
    assert np.cos(truth.L_b[-1]) * 6.4e6 < 0.1


def test_ned_refuses_a_pole_and_names_the_option():
    cfg = _read(_waypoint(89, 0) + _waypoint(90, 0), 88, 0, 0)
    with pytest.raises(ConfigError, match=r'line 7: `lat_deg` 90 is at a pole.*nav_frame="wander"'):
        build_trajectory_from_config(cfg)
    mission = mission_from_dict(cfg)
    for refused in (validate, build, preview_track, leg_summary):
        with pytest.raises(ConfigError, match='at a pole.*nav_frame="wander"'):
            refused(mission)
    across = _read(_waypoint(89, 180), 89, 0, 0)
    with pytest.raises(ConfigError, match='too close to a pole.*nav_frame="wander"'):
        build_trajectory_from_config(across)


def test_a_runway_almost_opposite_is_an_error_at_its_line():
    landing = ("  - {type: landing, site: {lat_deg: -65, lon_deg: 30.2, elevation_ft: 0, "
               "heading_deg: 0}, approach: {speed_kt: 140}, touchdown: {speed_kt: 125}}\n")
    with pytest.raises(ConfigError, match=r"line 6: phase 1 \(landing\): .*almost opposite"):
        _fly(_read(landing, 65, -150, 0))


def test_an_unknown_frame_is_refused():
    cfg = _read(_waypoint(66, -150), 65, -150, 0)
    mission = mission_from_dict(cfg)
    for call in (lambda: build_trajectory_from_config(cfg, nav_frame="ecef"),
                 lambda: build(mission, nav_frame="ecef"),
                 lambda: preview_track(mission, nav_frame="ecef")):
        with pytest.raises(ValueError, match="nav_frame: 'ecef'"):
            call()


@pytest.mark.parametrize("lat", [18.0, -45.0, 80.0, 89.0])
@pytest.mark.parametrize("pattern", ["type: figure_eight, loops: 1, axis_deg: 90",
                                     "type: raster, track_deg: 90, line_length_nm: 5, "
                                     "line_spacing_m: 2000, lines: 2",
                                     "type: racetrack, laps: 1, inbound_course_deg: 90"])
def test_a_pattern_reached_on_its_own_course_starts_at_the_fix(lat, pattern):
    # The straight start is a great circle in wander axes, so the rhumb leg
    # after it arrives a little off the course: by 0.24° at 89° N (#312).
    cfg = _read(_waypoint(lat, 1.0, f", pattern: {{{pattern}}}"), lat, 0.0, 90.0, path="rhumb")
    took = {}
    for frame in ("ned", "wander"):
        flown = _fly_phases(cfg, 0.1, frame)
        (_, first, last), = flown.patterns
        took[frame] = (last - first) * 0.1
    assert took["wander"] == pytest.approx(took["ned"], abs=5.0)


def test_a_pattern_starting_a_little_off_its_course_turns_gently():
    cfg = _read(_waypoint(89.0, 1.0, ", pattern: {type: figure_eight, loops: 1, axis_deg: 90}"),
                89.0, 0.0, 90.0, path="rhumb")
    truth = _fly(cfg)
    # The bank angle of its turns is 25°
    assert np.degrees(np.abs(truth.C_b_w.as_euler("ZYX")[:, 2])).max() < 25.0


def test_a_pattern_reached_well_off_its_course_still_joins_it():
    phases = _waypoint(60.0, 1.0, ", pattern: {type: figure_eight, loops: 1, axis_deg: 91}")
    flown = _fly_phases(_read(phases, 60.0, 0.0, 90.0, path="rhumb"), 0.1, "wander")
    (_, first, last), = flown.patterns
    assert (last - first) * 0.1 > 400.0


START = "{lat_deg: 18, lon_deg: 0, alt_ft: 10000, heading_deg: 90, speed_kt: 220}"


def _ned_mission(start_more="", climb_more="", lat=18.0):
    return f"""format: 2
start: {{airborne: {START}{start_more}}}
simulation_time: {{dt_s: 0.1}}
phases:
  - {{type: climb, pitch_deg: 5, speed_kt: 250, to_altitude_ft: 11000{climb_more}}}
  - {{type: waypoint, lat_deg: {lat}, lon_deg: 0.5, alt_ft: 11000}}
"""


@pytest.mark.parametrize("more", [{"start_more": ", note: hello"},
                                  {"climb_more": ", lat_deg: null"},
                                  {"climb_more": ", lat_deg: here"},
                                  {"climb_more": ", lat_deg: 90"}])
def test_keys_the_checker_ignores_dont_change_the_flight(more):
    plain, extra = (build_trajectory_from_config(read_mission_text(_ned_mission(**m))).truth
                    for m in ({}, more))
    np.testing.assert_array_equal(extra.f_ib_b, plain.f_ib_b)
    np.testing.assert_array_equal(extra.lambda_b, plain.lambda_b)


@pytest.mark.parametrize("text, line", [
    (_ned_mission(lat=90), 6),
    (_ned_mission().replace("lat_deg: 18,", "lat_deg: -90,"), 2),
    (_ned_mission() + "  - {type: landing, site: {lat_deg: 90, lon_deg: 0, elevation_ft: 0, "
     "heading_deg: 0}, approach: {speed_kt: 140}, touchdown: {speed_kt: 120}}\n", 7)],
    ids=["waypoint", "start", "landing"])
def test_ned_refuses_every_position_flown_at_a_pole(text, line):
    # Read for wander axes, so that the build has to notice.
    cfg = read_mission_text(text, nav_frame="wander")
    with pytest.raises(ConfigError, match='nav_frame="wander"') as error:
        build_trajectory_from_config(cfg)
    assert error.value.line == line
