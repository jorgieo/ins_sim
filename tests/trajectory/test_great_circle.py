"""Great-circle legs: the inverse geodesic problem, and flying them."""

import numpy as np
import pytest

from ins_sim.config.checks import ConfigError, read_mission_text
from ins_sim.config.mission import (Airborne, Defaults, Mission, SpeedRamp, Waypoint, build,
                                    dump_mission, mission_from_dict)
from ins_sim.core.wander import wander_matrix
from ins_sim.trajectory.great_circle import follow_great_circle, great_circle
from ins_sim.trajectory.kinematics import TruthTrajectory, _rhumb_line
from ins_sim.trajectory.preview import leg_summary, preview_track


def _apart(L_b, lambda_b, lat_deg, lon_deg):
    """Distance between two nearby points [m], at the poles too."""
    down = [wander_matrix(L, lam, 0.0)[2] for L, lam in
            ((L_b, lambda_b), (np.radians(lat_deg), np.radians(lon_deg)))]
    return float(np.linalg.norm(down[0] - down[1])) * 6.4e6


# GeographicLib's documented example, JFK to LHR, and other values of its Geodesic.Inverse
@pytest.mark.parametrize("points, heading_deg, distance_m", [
    ((40.6, -73.8, 51.6, -0.5), 51.198882845579824, 5_551_759.400),
    ((-30.0, 0.0, 29.9, 178.0), 94.07226996427667, 19_835_680.676),
    ((0.0, 0.0, 0.0, 178.9), 90.0, 19_915_056.903),
    ((89.0, 0.0, 89.0, 180.0), 0.0, 223_387.730),
    ((-89.0, 10.0, -88.0, -100.0), 228.14721884303253, 281_851.518),
    ((60.0, 175.0, 62.0, -170.0), 68.16072425696152, 839_514.014),
    ((18.4949, -67.1294, 18.85, -66.80), 41.42778598270493, 52_464.305)])
def test_the_inverse_agrees_with_geographiclib(points, heading_deg, distance_m):
    heading, distance = great_circle(*points)
    assert (heading - heading_deg + 180.0) % 360.0 - 180.0 == pytest.approx(0.0, abs=1e-8)
    assert distance == pytest.approx(distance_m, abs=3e-3)


def test_following_it_agrees_with_karney():
    # Karney (2013), Table 2: 10,000 km from 40° N at a heading of 30°
    L_b, lambda_b, psi = follow_great_circle(40.0, 0.0, 30.0, [0.0, 1e7])
    assert np.degrees([L_b[0], lambda_b[0], psi[0]]) == pytest.approx([40.0, 0.0, 30.0])
    assert np.degrees([L_b[1], lambda_b[1], psi[1]]) == pytest.approx(
        [41.79331020506, 137.84490004377, 149.09016931807], abs=1e-8)


def test_a_negative_distance_is_refused():
    with pytest.raises(ValueError, match="0 or more"):
        follow_great_circle(40.0, 0.0, 30.0, [0.0, -1.0])


@pytest.mark.parametrize("points", [(0.0, 0.0, 0.0, 180.0), (90.0, 0.0, -90.0, 0.0),
                                    (45.0, 10.0, -44.8, -170.2)])
def test_opposite_points_are_refused(points):
    with pytest.raises(ValueError, match="almost opposite"):
        great_circle(*points)


def test_a_leg_between_the_same_point_has_no_length():
    assert great_circle(50.0, 10.0, 50.0, 10.0) == (0.0, 0.0)


# The truth's position steps are first order: 0.14 m on the last, 4,500 km leg
# at 1 s steps, and a tenth of that at 0.1 s
@pytest.mark.parametrize("points, atol_m", [
    ((89.0, 0.0, 89.0, 180.0), 1e-3), ((89.0, 0.0, 88.5, 140.0), 1e-3),
    ((-70.0, 10.0, -85.0, 170.0), 0.1), ((90.0, 20.0, 85.0, -40.0), 0.02),
    ((45.0, 0.0, 49.0, 60.0), 0.2)])
def test_flying_straight_in_wander_axes_ends_on_the_point(points, atol_m):
    h_b, tau_i = 3000.0, 1.0
    heading, distance = great_circle(*points, h_b)
    n = round(distance / (130.0 * tau_i))
    v, psi = distance / (n * tau_i), np.radians(heading)
    truth = TruthTrajectory.from_wander_profile(
        np.tile([v * np.cos(psi), v * np.sin(psi), 0.0], (n + 1, 1)), tau_i, *points[:2], h_b)
    assert _apart(truth.L_b[-1], truth.lambda_b[-1], *points[2:]) < atol_m
    if points[3] == 180.0:                                  # it crosses the pole
        assert (np.pi / 2 - truth.L_b.max()) * 6.4e6 < 130.0


# =========================================================================
# In a mission
# =========================================================================
def _mission(fixes, default="great_circle", start=(65.0, -150.0), heading_deg=60.0, after=(),
             **keys):
    return Mission(
        start=Airborne(lat_deg=start[0], lon_deg=start[1], alt_ft=5000.0,
                       heading_deg=heading_deg, speed_kt=250.0),
        phases=[*(Waypoint(lat_deg=lat, lon_deg=lon, alt_ft=alt, **keys)
                  for lat, lon, alt in fixes), *after],
        defaults=Defaults(path=default), dt_s=1.0)


def _miss(truth, lat_deg, lon_deg):
    """The least distance to a point [m], and the sample it is at."""
    east = (truth.lambda_b - np.radians(lon_deg) + np.pi) % (2.0 * np.pi) - np.pi
    miss = np.hypot((truth.L_b - np.radians(lat_deg)) * 6.39e6,
                    east * 6.39e6 * np.cos(np.radians(lat_deg)))
    return miss.min(), int(miss.argmin())


@pytest.mark.parametrize("start, fixes", [
    ((65.0, -150.0), [(68.0, -135.0, 15000.0), (66.0, -125.0, 9000.0)]),
    ((60.0, 178.0), [(61.0, -175.0, 5000.0)]),               # over the date line
    ((-70.0, 10.0), [(-72.0, 25.0, 5000.0)])])
def test_a_great_circle_leg_ends_on_its_waypoint(start, fixes):
    mission = _mission(fixes, start=start)
    truth = build(mission).truth
    for lat, lon, alt_ft in fixes:
        miss, k = _miss(truth, lat, lon)
        assert miss < 10.0                                   # a corner is rounded by metres
        assert truth.h_b[k] == pytest.approx(alt_ft * 0.3048, abs=1.0)
    assert _apart(truth.L_b[-1], truth.lambda_b[-1], *fixes[-1][:2]) < 0.1
    assert np.degrees(np.abs(truth.euler_nb[:, 0])).max() < 26.0


def test_a_great_circle_leg_is_the_shorter_one():
    fix = (65.5, -120.0, 5000.0)
    great, rhumb = (leg_summary(_mission([fix], path)).legs[0]
                    for path in ("great_circle", "rhumb"))
    h_b = 5000.0 * 0.3048
    expected = (great_circle(65.0, -150.0, *fix[:2], h_b)[1]
                - _rhumb_line(65.0, -150.0, *fix[:2], h_b)[1])
    assert expected < -10e3
    # The turns onto the two legs differ a little
    assert great.distance - rhumb.distance == pytest.approx(expected, abs=1000.0)
    assert great.duration < rhumb.duration


def test_the_preview_is_the_truth_on_a_great_circle():
    mission = _mission([(68.0, -135.0, 15000.0)])
    track, truth = preview_track(mission), build(mission).truth
    np.testing.assert_allclose(track.L_b, truth.L_b, atol=1e-12)
    np.testing.assert_allclose(track.lambda_b, truth.lambda_b, atol=1e-12)


def test_the_next_phase_goes_on_at_the_leg_s_last_heading():
    fix = (65.5, -120.0, 5000.0)
    after = [SpeedRamp(duration_s=60.0, speed_end_kt=260.0)]
    truth = build(_mission([fix], after=after)).truth
    heading = np.degrees(truth.euler_nb[:, 2]) % 360.0
    _, k = _miss(truth, *fix[:2])
    back, _ = great_circle(*fix[:2], np.degrees(truth.L_b[k - 500]),
                           np.degrees(truth.lambda_b[k - 500]))
    assert heading[-1] == pytest.approx((back + 180.0) % 360.0, abs=0.01)
    assert heading[-1] - heading[60] > 25.0                  # it has turned on the way
    assert np.degrees(np.abs(truth.euler_nb[k - 100:, 0])).max() < 0.1       # with no corner


def test_a_waypoint_s_own_path_wins_over_the_default():
    fix = [(68.0, -135.0, 5000.0)]
    truth = {(default, own): build(_mission(fix, default, path=own)).truth.L_b
             for default in ("rhumb", "great_circle") for own in (None, "rhumb", "great_circle")}
    for own in ("rhumb", "great_circle"):
        for default in ("rhumb", "great_circle"):
            np.testing.assert_array_equal(truth[default, own], truth[own, None])
    assert len(truth["rhumb", None]) != len(truth["great_circle", None])


def test_a_leg_past_a_pole_is_an_error_in_ned():
    for lon, message in ((180.0, "too close to a pole"), (175.0, "too close to a pole")):
        mission = _mission([(89.0, lon, 5000.0)], start=(89.0, 0.0), heading_deg=0.0)
        with pytest.raises(ConfigError, match=f"waypoint 1: .*{message}"):
            build(mission)
    # 180 km from it, North turns slowly enough
    build(_mission([(88.0, 90.0, 5000.0)], start=(88.0, 0.0), heading_deg=45.0))


def test_an_error_names_the_line_of_the_leg():
    for own, key in ((None, "lat_deg: -64.9"), ("great_circle", "path: great_circle")):
        mission = _mission([(-64.9, 30.0, 5000.0)], start=(65.0, -150.0), path=own)
        with pytest.raises(ConfigError, match="waypoint 1: .*almost opposite") as exc:
            build(mission)
        lines = dump_mission(mission).splitlines()
        assert lines[exc.value.line - 1].strip(" -") == key
        assert exc.value.line > lines.index("phases:")


def test_the_path_is_written_and_read_back():
    mission = _mission([(68.0, -135.0, 5000.0)], path="rhumb")
    text = dump_mission(mission)
    assert "\n  path: great_circle\n" in text and "\n    path: rhumb\n" in text
    assert mission_from_dict(read_mission_text(text)) == mission


@pytest.mark.parametrize("own, default, where", [
    ("direct", "rhumb", r'phase 1 \(waypoint\)'), (None, "geodesic", "`defaults`")])
def test_an_unknown_path_is_refused(own, default, where):
    text = dump_mission(_mission([(68.0, -135.0, 5000.0)], default, path=own))
    with pytest.raises(ConfigError, match=f"{where}: `path` must be rhumb or great_circle, not "):
        read_mission_text(text)


def test_format_1_has_no_path():
    text = """\
departure: {lat_deg: 18.5, lon_deg: -67.1, alt_ft: 200}
simulation_time: {dt_s: 1.0}
phases:
  - {type: ground_roll, heading_deg: 72, run_length_m: 1800, speed_final_kt: 150}
  - {type: waypoint, lat_deg: 19, lon_deg: -66, alt_ft: 200, path: rhumb}
"""
    with pytest.raises(ConfigError, match="`path` needs `format: 2`"):
        read_mission_text(text)
