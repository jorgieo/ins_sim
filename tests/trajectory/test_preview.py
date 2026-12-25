"""The track preview: points, phase starts, outlines, legs, accuracy and speed (#168 to #170)."""

import time
from pathlib import Path

import numpy as np
import pytest

from ins_sim.config import default_trajectory_path
from ins_sim.config.checks import ConfigError, read_mission, read_mission_text
from ins_sim.config.mission import build, mission_from_dict
from ins_sim.trajectory.kinematics import _rhumb_line, build_trajectory_from_config
from ins_sim.trajectory.preview import leg_summary, preview_track

FIXES = {3: (18.80, -66.90), 4: (18.70, -67.40), 5: (18.60, -67.50), 6: (18.60, -67.30)}
PHASES = """
  - {type: waypoint, lat_deg: 18.80, lon_deg: -66.90, alt_ft: 6000, speed_kt: 180,
     pattern: {type: raster, track_deg: 90, line_length_nm: 3, line_spacing_m: 1500, lines: 3,
               exit: {alt_ft: 4000, speed_kt: 200}}}
  - {type: waypoint, lat_deg: 18.70, lon_deg: -67.40, alt_ft: 4000,
     pattern: {type: racetrack, inbound_course_deg: 80, laps: 1}}
  - {type: waypoint, lat_deg: 18.60, lon_deg: -67.50, alt_ft: 4000,
     pattern: {type: figure_eight, loops: 1, exit: {alt_ft: 3000}}}
  - {type: waypoint, lat_deg: 18.60, lon_deg: -67.30, alt_ft: 3000,
     pattern: {type: orbit, turns: 2}}
  - {type: speed_ramp, duration_s: 20, speed_end_kt: 150}
  - {type: landing, runway: {airport: TJBQ, runway: "08"},
     approach: {speed_kt: 140}, touchdown: {speed_kt: 125}}
"""
GROUND = """format: 2
start: {on_ground: {runway: {airport: TJBQ, runway: "08"}}}
simulation_time: {dt_s: 0.1}
phases:
  - {type: ground_roll, run_length_m: 1800, speed_final_kt: 150}
  - {type: takeoff, pitch_deg: 10, speed_kt: 220, duration_s: 20}
  - {type: climb, pitch_deg: 8, speed_kt: 220, to_altitude_ft: 6000}""" + PHASES
AIRBORNE = """format: 2
start:
  airborne: {lat_deg: 18.6, lon_deg: -67.0, alt_ft: 6000, heading_deg: 90, speed_kt: 180}
simulation_time: {dt_s: 0.1}
phases:""" + PHASES


@pytest.fixture(scope="module", params=[GROUND, AIRBORNE], ids=["ground", "airborne"])
def flown(request):
    """(mission text, its preview, its truth), built once."""
    mission = mission_from_dict(read_mission_text(request.param))
    return request.param, preview_track(mission), build(mission).truth


def _off_m(L_b, lambda_b, truth, k):
    """How far positions are from the truth's samples k, horizontally [m]."""
    return 6.4e6 * np.hypot(L_b - truth.L_b[k], (lambda_b - truth.lambda_b[k]) * np.cos(L_b))


def test_the_points_are_the_truths(flown):
    _, track, truth = flown
    k = np.round(track.t / truth.tau_i).astype(int)
    np.testing.assert_allclose(track.t, truth.t[k], atol=1e-9)
    assert _off_m(track.L_b, track.lambda_b, truth, k).max() < 1e-3
    np.testing.assert_allclose(track.h_b, truth.h_b[k], atol=1e-6)


def test_the_points_cover_the_flight_dt_apart(flown):
    _, track, truth = flown
    assert track.t[0] == 0.0
    assert track.t[-1] == pytest.approx(truth.t[-1])
    steps = np.diff(track.t)
    assert steps.min() > 0.0 and steps.max() < 1.0 + 1e-9
    assert len(track.t) < len(truth.t) / 8


def test_each_phase_starts_where_the_phases_before_it_end(flown):
    text, track, _ = flown
    cfg = read_mission_text(text)
    assert len(track.phase_start) == len(cfg["phases"])
    for n in range(1, len(cfg["phases"])):
        before = build_trajectory_from_config({**cfg, "phases": cfg["phases"][:n]}).truth
        assert track.t[track.phase_start[n]] == pytest.approx(before.t[-1])


def test_the_first_phase_starts_at_once_on_the_ground_and_after_a_lead_in_the_air():
    ground, air = (preview_track(mission_from_dict(read_mission_text(text)))
                   for text in (GROUND, AIRBORNE))
    assert ground.phase_start[0] == 0
    assert air.t[air.phase_start[0]] == pytest.approx(8.3)     # 4 sigma of 2 s, and 3 samples


def test_outlines_run_from_the_fix_to_the_end_of_the_phase(flown):
    text, track, _ = flown
    first = 3 if text is GROUND else 0
    assert [p.type for p in track.patterns] == ["raster", "racetrack", "figure_eight", "orbit"]
    assert [p.phase for p in track.patterns] == [first + n for n in range(4)]
    for outline, (lat_deg, lon_deg) in zip(track.patterns, FIXES.values()):
        _, miss_m = _rhumb_line(np.degrees(outline.L_b[0]), np.degrees(outline.lambda_b[0]),
                                lat_deg, lon_deg)
        assert miss_m < 30.0            # the smoothing rounds the turn onto the pattern
        end = track.phase_start[outline.phase + 1]
        n = len(outline.L_b)
        np.testing.assert_array_equal(outline.L_b, track.L_b[end + 1 - n:end + 1])
        np.testing.assert_array_equal(outline.lambda_b, track.lambda_b[end + 1 - n:end + 1])


def test_an_orbits_outline_is_its_circle(flown):
    _, track, _ = flown
    orbit = track.patterns[-1]
    north = 6.4e6 * (orbit.L_b - orbit.L_b[0])
    east = 6.4e6 * (orbit.lambda_b - orbit.lambda_b[0]) * np.cos(orbit.L_b[0])
    speed = 200 * 0.514444
    diameter = 2.0 * speed ** 2 / (9.80665 * np.tan(np.radians(25.0)))
    assert np.ptp(north) == pytest.approx(diameter, rel=0.02)
    assert np.ptp(east) == pytest.approx(diameter, rel=0.02)


@pytest.mark.parametrize("dt", [0.01, 7.3, 1e9])
def test_a_spacing_only_thins_the_track(dt):
    mission = mission_from_dict(read_mission_text(AIRBORNE))
    track, usual = preview_track(mission, dt=dt), preview_track(mission)
    assert track.t[-1] == usual.t[-1]
    np.testing.assert_array_equal(track.t[track.phase_start], usual.t[usual.phase_start])
    assert np.diff(track.t).max() <= max(dt, 0.1) + 0.05 + 1e-9


@pytest.mark.parametrize("name", ["dt", "tau_i"])
@pytest.mark.parametrize("step", [0, 0.0, -1.0, float("nan"), float("inf"), True, False])
def test_a_time_step_must_be_a_finite_number_above_zero(name, step):
    with pytest.raises(ValueError, match=f"^{name} must be a finite number above 0"):
        preview_track(mission_from_dict(read_mission_text(AIRBORNE)), **{name: step})


def test_a_mission_without_a_time_step_needs_one():
    mission = mission_from_dict(read_mission_text(AIRBORNE))
    mission.dt_s = None
    with pytest.raises(ConfigError, match="dt_s"):
        preview_track(mission)
    assert preview_track(mission, tau_i=0.5).t[-1] > 0.0


def test_a_broken_mission_is_refused():
    mission = mission_from_dict(read_mission_text(AIRBORNE))
    mission.phases[0].pattern.lines = 0
    with pytest.raises(ConfigError, match="lines"):
        preview_track(mission)


# =========================================================================
# Leg summary
KT = 0.514444


def test_the_totals_are_the_truths(flown):
    _, track, truth = flown
    assert track.summary.duration == pytest.approx(truth.t[-1])
    v_h = np.hypot(truth.v_eb_n[:-1, 0], truth.v_eb_n[:-1, 1])
    assert track.summary.distance == pytest.approx(v_h.sum() * truth.tau_i)


def test_the_legs_cover_the_flight_after_the_lead(flown):
    _, track, _ = flown
    legs = track.summary.legs
    starts = np.append(track.t[track.phase_start], track.t[-1])
    np.testing.assert_allclose([leg.duration for leg in legs], np.diff(starts), atol=1e-6)
    assert sum(leg.duration for leg in legs) + starts[0] == pytest.approx(track.summary.duration)
    lead_m = starts[0] * 180.0 * KT     # only the airborne start has one, at 180 kt
    assert (sum(leg.distance for leg in legs) + lead_m
            == pytest.approx(track.summary.distance, abs=1.0))


def test_the_speeds_are_the_missions(flown):
    text, track, _ = flown
    speeds = [(150, 220), (220, 220), (220, 200)] if text is GROUND else [(180, 200)]
    if text is GROUND:
        speeds.insert(0, (0, 150))
    speeds += [(200, 200)] * 3 + [(200, 150), (150, 0)]
    got = [(leg.speed_start / KT, leg.speed_end / KT) for leg in track.summary.legs]
    np.testing.assert_allclose(got, speeds, atol=1e-9)


def test_a_ground_roll_covers_its_run_length():
    legs = leg_summary(mission_from_dict(read_mission_text(GROUND))).legs
    assert legs[0].distance == pytest.approx(1800.0, rel=0.01)


def test_leg_summary_is_the_previews(flown):
    text, track, _ = flown
    assert leg_summary(mission_from_dict(read_mission_text(text))) == track.summary


def _legs_in_the_air(phases, heading_deg=90.0, tau_i=None):
    """The legs of phases flown from an airborne start at 180 kt."""
    text = f"""format: 2
start:
  airborne: {{lat_deg: 18.6, lon_deg: -67.4, alt_ft: 3000, heading_deg: {heading_deg},
             speed_kt: 180}}
simulation_time: {{dt_s: 0.1}}
phases:
{phases}"""
    return leg_summary(mission_from_dict(read_mission_text(text)), tau_i=tau_i).legs


LANDING = """  - type: landing
    runway: {airport: TJBQ, runway: "08"}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 125}
"""


@pytest.mark.parametrize("heading_deg", np.arange(137.0, 145.0, 0.5))
def test_a_landing_starts_at_the_speed_it_is_entered_at(heading_deg):
    # Near 141 deg its first turn takes one step, whose speed is far off 180 kt
    # to fit the turn's length.
    leg, = _legs_in_the_air(LANDING, heading_deg, tau_i=1.0)
    assert leg.speed_start / KT == pytest.approx(180.0)
    assert leg.speed_end == 0.0


def test_a_touch_and_go_and_a_landing_that_ends():
    legs = _legs_in_the_air(LANDING + """    after_touchdown: touch_and_go
  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}
  - {type: climb, pitch_deg: 8, speed_kt: 180, to_altitude_ft: 3000}
""" + LANDING + "    after_touchdown: end\n")
    np.testing.assert_allclose([(leg.speed_start / KT, leg.speed_end / KT) for leg in legs],
                               [(180, 125), (125, 160), (160, 180), (180, 125)], atol=0.05)


def test_a_whole_number_time_step_gives_floats():
    leg, = _legs_in_the_air(LANDING, tau_i=1)
    assert [type(value) for value in leg] == [float] * 4


def test_a_phase_with_nothing_to_fly_keeps_the_speed():
    level = AIRBORNE.split("phases:")[0] + """phases:
  - {type: climb, pitch_deg: 5, speed_kt: 180, to_altitude_ft: 6000}
  - {type: speed_ramp, duration_s: 20, speed_end_kt: 200}
"""
    climb, ramp = leg_summary(mission_from_dict(read_mission_text(level))).legs
    assert (climb.distance, climb.duration) == (0.0, 0.0)
    assert climb.speed_start == climb.speed_end == pytest.approx(180.0 * KT)
    assert ramp.speed_end == pytest.approx(200.0 * KT)


@pytest.mark.parametrize("tau_i", [0, -1.0, float("nan"), True])
def test_leg_summary_refuses_a_bad_time_step(tau_i):
    with pytest.raises(ValueError, match="^tau_i must be a finite number above 0"):
        leg_summary(mission_from_dict(read_mission_text(AIRBORNE)), tau_i=tau_i)


# =========================================================================
# Accuracy and speed
REPO = Path(__file__).parents[2]
LANDINGS = """format: 2
start:
  airborne: {lat_deg: 18.6, lon_deg: -67.4, alt_ft: 3000, heading_deg: 90, speed_kt: 180}
simulation_time: {dt_s: 0.1}
phases:
""" + LANDING + """    after_touchdown: touch_and_go
  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}
  - {type: climb, pitch_deg: 8, speed_kt: 180, to_altitude_ft: 3000}
""" + LANDING + """  - {type: ground_roll, run_length_m: 1500, speed_final_kt: 150}
  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}
"""
# Across 70 degrees of latitude, where the Earth's radii change the most
FAR = """format: 2
start:
  airborne: {lat_deg: -5.0, lon_deg: -60.0, alt_ft: 35000, heading_deg: 20, speed_kt: 480}
simulation_time: {dt_s: 1.0}
phases:
  - {type: waypoint, lat_deg: 65.0, lon_deg: -20.0, alt_ft: 35000}
"""
MISSIONS = {
    "packaged": default_trajectory_path(),
    "training flight": REPO / "docs/examples/missions/training_flight.yaml",
    "training sortie": REPO / "docs/examples/missions/training_sortie.yaml",
    "raster": REPO / "tests/fixtures/bqn_raster.yaml",
    "racetrack": REPO / "tests/fixtures/bqn_racetrack.yaml",
    "figure-eight": REPO / "tests/fixtures/bqn_figure_eight.yaml",
    "touch and go, then a stop": LANDINGS,
    "far across latitudes": FAR,
}


@pytest.mark.parametrize("source", MISSIONS.values(), ids=MISSIONS.keys())
def test_the_drawn_track_is_the_truths_at_every_moment(source):
    mission = mission_from_dict(read_mission_text(source) if isinstance(source, str)
                                else read_mission(source))
    track, truth = preview_track(mission), build(mission).truth
    assert track.t[-1] == pytest.approx(truth.t[-1])
    assert track.summary.duration == pytest.approx(truth.t[-1])
    # A map draws straight lines between the points. They cut the corners of
    # turns by under 1 m, where a coarse step is 60 to 260 m of flight.
    L_b, lambda_b, h_b = (np.interp(truth.t, track.t, x)
                          for x in (track.L_b, track.lambda_b, track.h_b))
    off_m = np.hypot(_off_m(L_b, lambda_b, truth, slice(None)), h_b - truth.h_b)
    assert off_m.max() < 1.0


def test_the_packaged_mission_previews_in_under_0_3_s():
    mission = mission_from_dict(read_mission(default_trajectory_path()))
    # Loose: one run in ten is enough, as a busy machine can slow any of them.
    fastest = np.inf
    for _ in range(10):
        start = time.perf_counter()
        preview_track(mission)
        fastest = min(fastest, time.perf_counter() - start)
        if fastest < 0.3:
            break
    assert fastest < 0.3
