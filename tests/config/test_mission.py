"""The mission model: dataclasses built from a checked mission mapping (#144)."""

import re
from dataclasses import MISSING, fields
from pathlib import Path

import numpy as np
import pytest

from ins_sim.config import default_trajectory_path
from ins_sim.config.checks import read_mission
from ins_sim.config.runways import find_runway
from ins_sim.config.mission import (Airborne, Approach, Climb, Defaults, FigureEight, GroundRoll,
                                    Landing, LandingAssessment, Mission, OnGround, Orbit,
                                    PatternExit, Racetrack, Raster, RunwayRef, Site, SpeedRamp,
                                    Takeoff, Touchdown, Waypoint,
                                    build, dump_mission, mission_from_dict, validate)

ROOT = Path(__file__).resolve().parents[2]
FIXTURES = ROOT / "tests" / "fixtures"
# Every mission in the repo: the packaged one, the docs missions and the
# test fixtures (format 1 included). A YAML file counts as a mission when it
# has `phases`, as in the app; new missions join the tests by themselves.
MISSION_FILES = [Path(default_trajectory_path())] + [
    path for folder in (ROOT / "docs" / "examples" / "missions", FIXTURES)
    for path in sorted(folder.glob("*.yaml"))
    if re.search(r"^phases:", path.read_text(encoding="utf-8"), re.M)
]


def _model(tmp_path, text):
    path = tmp_path / "mission.yaml"
    path.write_text(text, encoding="utf-8")
    return mission_from_dict(read_mission(path))


AIRBORNE_START = Airborne(lat_deg=18.5, lon_deg=-67.0, alt_ft=5000.0, heading_deg=90.0,
                          speed_kt=250.0)
AIRBORNE = """format: 2
name: Survey
description: A short survey.
start:
  airborne: {lat_deg: 18.5, lon_deg: -67.0, alt_ft: 5000, heading_deg: 90, speed_kt: 250}
defaults: {bank_angle_deg: 30}
simulation_time: {dt_s: 0.5}
phases:
  - {type: speed_ramp, duration_s: 30, speed_end_mach: 0.5, label: Faster}
  - type: waypoint
    lat_deg: 18.6
    lon_deg: -66.9
    alt_ft: 6000
    speed_kt: 280
    label: Box
    pattern: {type: orbit, turns: 2, direction: left, bank_angle_deg: 30}
  - {type: climb, pitch_deg: -4, speed_kt: 280, to_altitude_ft: 3000}
  - {type: speed_ramp, duration_s: 10, speed_end_kt: 200}
"""


@pytest.mark.parametrize("path", MISSION_FILES, ids=lambda p: p.name)
def test_every_packaged_docs_and_fixture_mission_converts(path):
    mission = mission_from_dict(read_mission(path))
    assert isinstance(mission, Mission)
    assert len(mission.phases) == len(read_mission(path)["phases"])
    assert [p.TYPE for p in mission.phases] == [p["type"] for p in read_mission(path)["phases"]]


def test_a_format_1_file_gives_the_same_model_as_its_twin():
    # The format 1 file has the packaged mission's phases, from its own site.
    one = mission_from_dict(read_mission(FIXTURES / "bqn_departure_format1.yaml"))
    two = mission_from_dict(read_mission(default_trajectory_path()))
    assert one.start == OnGround(site=Site(lat_deg=18.4949, lon_deg=-67.1294,
                                           elevation_ft=237.0, heading_deg=82.0))
    one.start = two.start
    assert one == two


def test_an_on_ground_start_and_its_phases(tmp_path):
    mission = mission_from_dict(read_mission(default_trajectory_path()))
    assert mission.start == OnGround(runway=RunwayRef(airport="TJBQ", runway="08"))
    assert mission.phases[0] == GroundRoll(run_length_m=1800.0, speed_final_kt=150.0)
    assert mission.phases[1] == Takeoff(pitch_deg=10.0, speed_kt=250.0, duration_s=20.0)
    assert mission.phases[2] == Climb(pitch_deg=10.0, speed_kt=250.0, to_altitude_ft=15000.0)
    assert mission.defaults == Defaults()
    assert mission.dt_s == 0.1
    assert mission.name == "BQN Rafael Hernandez Departure"
    assert mission.description is None


def test_an_airborne_start_defaults_labels_and_optional_keys(tmp_path):
    mission = _model(tmp_path, AIRBORNE)
    assert mission.start == Airborne(lat_deg=18.5, lon_deg=-67.0, alt_ft=5000.0,
                                     heading_deg=90.0, speed_kt=250.0)
    assert mission.defaults == Defaults(bank_angle_deg=30.0, max_climb_angle_deg=15.0,
                                        max_descent_angle_deg=6.0)
    assert (mission.name, mission.description, mission.dt_s) == ("Survey", "A short survey.", 0.5)
    ramp, waypoint, climb, ramp_kt = mission.phases
    assert ramp == SpeedRamp(duration_s=30.0, speed_end_mach=0.5, label="Faster")
    assert waypoint == Waypoint(lat_deg=18.6, lon_deg=-66.9, alt_ft=6000.0, speed_kt=280.0,
                                label="Box",
                                pattern=Orbit(turns=2, direction="left", bank_angle_deg=30.0))
    assert climb == Climb(pitch_deg=-4.0, speed_kt=280.0, to_altitude_ft=3000.0)
    assert ramp_kt == SpeedRamp(duration_s=10.0, speed_end_kt=200.0)


def test_numbers_become_floats_and_turns_an_int(tmp_path):
    mission = _model(tmp_path, AIRBORNE)
    assert type(mission.start.alt_ft) is float
    assert type(mission.defaults.bank_angle_deg) is float
    assert type(mission.phases[1].pattern.turns) is int


def test_optional_keys_left_out(tmp_path):
    text = AIRBORNE.replace("    speed_kt: 280\n", "").replace(
        "    pattern: {type: orbit, turns: 2, direction: left, bank_angle_deg: 30}\n", "")
    waypoint = _model(tmp_path, text).phases[1]
    assert (waypoint.speed_kt, waypoint.pattern) == (None, None)
    plain = AIRBORNE.replace(", direction: left, bank_angle_deg: 30", "")
    assert _model(tmp_path, plain).phases[1].pattern == Orbit(turns=2)


def test_a_racetrack_and_its_defaults(tmp_path):
    phases = _model(tmp_path, (FIXTURES / "bqn_racetrack.yaml").read_text(encoding="utf-8")).phases
    assert phases[0].pattern == Racetrack(laps=2)
    assert phases[1].pattern == Racetrack(
        inbound_course_deg=90.0, leg_length_nm=4.0, turns="left", laps=1, bank_angle_deg=30.0,
        exit=PatternExit(alt_ft=9000.0, speed_kt=200.0, change="last_leg"))
    assert type(phases[1].pattern.laps) is int
    text = dump_mission(Mission(start=AIRBORNE_START, phases=[
        Waypoint(lat_deg=18.6, lon_deg=-66.9, alt_ft=5000.0, pattern=phases[1].pattern)]))
    assert ("    pattern:\n      type: racetrack\n      inbound_course_deg: 90.0\n"
            "      leg_length_nm: 4.0\n      turns: left\n      laps: 1\n"
            "      bank_angle_deg: 30.0\n      exit:\n        alt_ft: 9000.0\n"
            "        speed_kt: 200.0\n        change: last_leg\n") in text


def test_a_figure_eight_and_its_defaults(tmp_path):
    text = (FIXTURES / "bqn_figure_eight.yaml").read_text(encoding="utf-8")
    phases = _model(tmp_path, text).phases
    assert phases[0].pattern == FigureEight(loops=2)
    assert phases[1].pattern == FigureEight(
        axis_deg=0.0, loops=1, first_turn="left", bank_angle_deg=30.0,
        exit=PatternExit(alt_ft=11000.0, speed_kt=200.0, change="last_leg"))
    assert type(phases[0].pattern.loops) is int
    text = dump_mission(Mission(start=AIRBORNE_START, phases=[
        Waypoint(lat_deg=18.6, lon_deg=-66.9, alt_ft=5000.0, pattern=phases[1].pattern)]))
    assert ("    pattern:\n      type: figure_eight\n      axis_deg: 0.0\n      loops: 1\n"
            "      first_turn: left\n      bank_angle_deg: 30.0\n      exit:\n") in text


def test_a_raster_and_its_defaults(tmp_path):
    text = (FIXTURES / "bqn_raster.yaml").read_text(encoding="utf-8")
    phases = _model(tmp_path, text).phases
    assert phases[0].pattern == Raster(line_length_nm=4.0, line_spacing_m=6000.0, lines=3)
    assert phases[1].pattern == Raster(
        track_deg=270.0, line_length_nm=3.0, line_spacing_m=1500.0, lines=4, first_turn="left",
        bank_angle_deg=30.0, exit=PatternExit(alt_ft=9000.0, speed_kt=200.0, change="last_leg"))
    assert type(phases[0].pattern.lines) is int
    text = dump_mission(Mission(start=AIRBORNE_START, phases=[
        Waypoint(lat_deg=18.6, lon_deg=-66.9, alt_ft=5000.0, pattern=phases[1].pattern)]))
    assert ("    pattern:\n      type: raster\n      track_deg: 270.0\n      line_length_nm: 3.0\n"
            "      line_spacing_m: 1500.0\n      lines: 4\n      first_turn: left\n"
            "      bank_angle_deg: 30.0\n      exit:\n") in text


def test_an_exit_keeps_what_it_gives(tmp_path):
    text = AIRBORNE.replace("bank_angle_deg: 30}", "bank_angle_deg: 30, exit: {alt_ft: 5500}}")
    pattern = _model(tmp_path, text).phases[1].pattern
    assert pattern.exit == PatternExit(alt_ft=5500.0)
    assert pattern.exit.change == "spread"
    assert _reread(tmp_path, _model(tmp_path, text)) == _model(tmp_path, text)


def test_each_phase_class_names_its_type():
    assert [cls.TYPE for cls in (GroundRoll, Takeoff, Climb, Waypoint, SpeedRamp)] == [
        "ground_roll", "takeoff", "climb", "waypoint", "speed_ramp"]


def test_the_classes_take_keywords_and_have_defaults():
    mission = Mission(start=Airborne(lat_deg=0, lon_deg=0, alt_ft=1000, heading_deg=0, speed_kt=200))
    assert (mission.phases, mission.defaults, mission.dt_s, mission.name) == ([], Defaults(), None, None)
    assert Mission.FORMAT == 2
    with pytest.raises(TypeError):
        Climb(5.0, 250.0, 3000.0)               # keyword arguments only


def test_an_unknown_default_is_left_out(tmp_path):
    text = AIRBORNE.replace("defaults: {bank_angle_deg: 30}",
                            "defaults: {bank_angle_deg: 30, bank_angle: 20, note: steep}")
    assert _model(tmp_path, text).defaults == Defaults(bank_angle_deg=30.0)


@pytest.mark.parametrize("value", ["auto", "0", "-0.1", "true", ".nan", ".inf"])
def test_a_dt_s_the_reader_left_unchecked_is_left_out(tmp_path, value):
    # read_mission checks dt_s only when the caller gives no time step.
    text = AIRBORNE.replace("simulation_time: {dt_s: 0.5}", f"simulation_time: {{dt_s: {value}}}")
    assert _model(tmp_path, text).dt_s is None


def test_a_speed_ramp_with_both_speeds(tmp_path):
    both = AIRBORNE.replace("speed_end_mach: 0.5,", "speed_end_mach: 0.5, speed_end_kt: 290,")
    assert _model(tmp_path, both).phases[0] == SpeedRamp(
        duration_s=30.0, speed_end_kt=290.0, speed_end_mach=0.5, label="Faster")
    # The reader checks only the Mach number then, as it is the one used.
    for unused in ("fast", "0", "-10"):
        bad_kt = AIRBORNE.replace("speed_end_mach: 0.5,",
                                  f"speed_end_mach: 0.5, speed_end_kt: {unused},")
        assert _model(tmp_path, bad_kt).phases[0].speed_end_kt is None


@pytest.mark.parametrize("value, name", [("101", "101"), ("2026-12-19", "2026-12-19"),
                                         ("'Survey'", "Survey")])
def test_a_name_becomes_text(tmp_path, value, name):
    assert _model(tmp_path, AIRBORNE.replace("name: Survey", f"name: {value}")).name == name


# --------------------------------------------------------------------------
# Writing (#145)
# --------------------------------------------------------------------------

GOLDEN = FIXTURES / "bqn_departure_dumped.yaml"


def _reread(tmp_path, mission):
    path = tmp_path / "dumped.yaml"
    path.write_text(dump_mission(mission), encoding="utf-8")
    return mission_from_dict(read_mission(path, need_dt=mission.dt_s is not None))


def test_the_packaged_mission_dumps_as_the_golden_file():
    # To refresh the golden file after a deliberate change to the writer,
    # write dump_mission's output for the packaged mission to it, and check
    # the diff.
    mission = mission_from_dict(read_mission(default_trajectory_path()))
    assert dump_mission(mission) == GOLDEN.read_text(encoding="utf-8")


def test_read_mission_accepts_the_golden_file():
    assert mission_from_dict(read_mission(GOLDEN, need_dt=True)) == mission_from_dict(
        read_mission(default_trajectory_path()))


def test_an_airborne_mission_with_labels_and_text_reads_back_the_same(tmp_path):
    mission = _model(tmp_path, AIRBORNE)
    assert _reread(tmp_path, mission) == mission


def test_the_key_order_is_fixed(tmp_path):
    text = dump_mission(_model(tmp_path, AIRBORNE))
    top = [line.split(":")[0] for line in text.splitlines() if line[:1].isalpha()]
    assert top == ["format", "name", "description", "start", "defaults", "simulation_time", "phases"]
    assert "  - type: speed_ramp\n    label: Faster\n    duration_s: 30.0\n" in text
    assert ("    pattern:\n      type: orbit\n      turns: 2\n      direction: left\n"
            "      bank_angle_deg: 30.0\n") in text


@pytest.mark.parametrize("text", [
    "101", "2026-12-19", "yes", "null", "a: b", "#tag", "- dash", "Café ° 30°",
    "two\nlines", "two\nlines\n", " leading space", "",
])
def test_text_reads_back_as_written(tmp_path, text):
    mission = _model(tmp_path, AIRBORNE)
    mission.name = mission.description = text
    mission.phases[0].label = text if text.strip() else "x"
    assert _reread(tmp_path, mission) == mission


def test_a_multiline_description_is_a_literal_block(tmp_path):
    mission = _model(tmp_path, AIRBORNE)
    mission.description = "Take off from BQN 08,\nsurvey a box, and land.\n"
    assert "description: |\n  Take off from BQN 08,\n  survey a box, and land.\n" in dump_mission(mission)


@pytest.mark.parametrize("value", [18.4949, 0.1, 1e-05, 123456.789, 1 / 3, -67.1294, 2e17])
def test_floats_read_back_exactly(tmp_path, value):
    mission = _model(tmp_path, AIRBORNE)
    mission.start.heading_deg = value       # any size and sign may be given
    assert _reread(tmp_path, mission).start.heading_deg == value


def test_left_out_values_are_not_written(tmp_path):
    mission = Mission(start=Airborne(lat_deg=18.5, lon_deg=-67.0, alt_ft=5000.0,
                                     heading_deg=90.0, speed_kt=250.0),
                      phases=[Waypoint(lat_deg=18.6, lon_deg=-66.9, alt_ft=5000.0)])
    text = dump_mission(mission)
    assert "name" not in text and "description" not in text and "label" not in text
    assert "speed_kt" not in text.split("phases:")[1] and "pattern" not in text
    assert "simulation_time: {}\n" in text
    assert _reread(tmp_path, mission) == mission


# --------------------------------------------------------------------------
# Round trip (#146)
# --------------------------------------------------------------------------

def test_the_round_trip_covers_every_kind_of_mission_file():
    names = {path.name for path in MISSION_FILES}
    assert {"bqn_departure.yaml", "training_flight.yaml",
            "training_sortie.yaml", "tiny_phases.yaml",
            "bqn_departure_format1.yaml", "bqn_departure_dumped.yaml",
            "bqn_racetrack.yaml", "bqn_figure_eight.yaml", "bqn_raster.yaml"} <= names


@pytest.mark.parametrize("path", MISSION_FILES, ids=lambda p: p.name)
def test_every_mission_round_trips(tmp_path, path):
    # Read, model, dump, read: the same model, and the same text again.
    first = mission_from_dict(read_mission(path))
    text = dump_mission(first)
    copy = tmp_path / path.name
    copy.write_text(text, encoding="utf-8")
    second = mission_from_dict(read_mission(copy))
    assert second == first
    assert dump_mission(second) == text


# --------------------------------------------------------------------------
# Checking and building (#148)
# --------------------------------------------------------------------------

from ins_sim.config.checks import ConfigError  # noqa: E402
from ins_sim.trajectory.kinematics import build_trajectory, build_trajectory_from_config  # noqa: E402


@pytest.mark.parametrize("path", MISSION_FILES, ids=lambda p: p.name)
def test_the_file_and_the_model_build_the_same_truth(path):
    from_file = build_trajectory(str(path), tau_i=1.0)
    from_model = build(mission_from_dict(read_mission(path)), tau_i=1.0)
    for name in ("L_b", "lambda_b", "h_b", "v_eb_n", "euler_nb", "f_ib_b", "omega_ib_b"):
        np.testing.assert_array_equal(getattr(from_model.truth, name), getattr(from_file.truth, name))
    assert (from_model.v_sprint, from_model.R_turn) == (from_file.v_sprint, from_file.R_turn)


@pytest.mark.parametrize("path", MISSION_FILES, ids=lambda p: p.name)
def test_every_mission_in_the_repo_validates(path):
    validate(mission_from_dict(read_mission(path)))


def test_build_uses_the_missions_time_step_when_given_none(tmp_path):
    mission = _model(tmp_path, AIRBORNE)                       # dt_s: 0.5
    assert build(mission).truth.tau_i == 0.5
    mission.dt_s = None
    with pytest.raises(ConfigError, match="has no `dt_s`"):
        build(mission)


@pytest.mark.parametrize("sim", [
    None, {}, {"dt_s": 0}, {"dt_s": -0.1}, {"dt_s": True},
    {"dt_s": "auto"}, {"dt_s": float("nan")}, {"dt_s": float("inf")},
])
def test_build_from_config_needs_a_time_step(sim):
    cfg = read_mission(default_trajectory_path())
    cfg["simulation_time"] = sim
    with pytest.raises(ValueError, match="no time step"):
        build_trajectory_from_config(cfg)


def _airborne(*phases):
    return Mission(start=Airborne(lat_deg=18.5, lon_deg=-67.0, alt_ft=5000.0,
                                  heading_deg=90.0, speed_kt=250.0), phases=list(phases))


def _on_ground(*phases):
    return Mission(start=OnGround(site=Site(lat_deg=18.5, lon_deg=-67.0, elevation_ft=0.0,
                                            heading_deg=90.0)), phases=list(phases))


ROLL = GroundRoll(run_length_m=1500.0, speed_final_kt=150.0)
TAKEOFF = Takeoff(pitch_deg=5.0, speed_kt=200.0, duration_s=10.0)


@pytest.mark.parametrize("mission, reason", [
    (_airborne(Climb(pitch_deg=0.0, speed_kt=250.0, to_altitude_ft=8000.0, label="Up")),
     'phase 1 (climb "Up"): `pitch_deg` must not be 0'),
    (_airborne(ROLL), "phase 1 (ground_roll): a mission with an airborne start can't begin"),
    (_airborne(TAKEOFF), "phase 1 (takeoff): a 'takeoff' must come straight after"),
    (_on_ground(TAKEOFF), "the first phase must be a 'ground_roll'"),
    (_on_ground(ROLL, SpeedRamp(duration_s=10.0, speed_end_mach=0.5)),
     "phase 2 (speed_ramp): speed_end_mach needs an earlier 'climb' or 'waypoint'"),
    (_on_ground(ROLL, TAKEOFF, SpeedRamp(duration_s=10.0)),
     "phase 3 (speed_ramp) has neither `speed_end_kt` nor `speed_end_mach`"),
    (_on_ground(ROLL, TAKEOFF, Waypoint(lat_deg=18.6, lon_deg=-66.9, alt_ft=3000.0,
                                        pattern=Orbit(turns=0))),
     "phase 3 (waypoint), `pattern` (orbit): `turns` must be above 0"),
    (_on_ground(ROLL, TAKEOFF, Waypoint(lat_deg=18.6, lon_deg=-66.9, alt_ft=3000.0,
                                        pattern=Racetrack(laps=2, leg_time_min=1.0,
                                                          leg_length_nm=5.0))),
     "phase 3 (waypoint), `pattern` (racetrack): give `leg_time_min` or `leg_length_nm`"),
    (_on_ground(ROLL, TAKEOFF, Waypoint(lat_deg=18.6, lon_deg=-66.9, alt_ft=3000.0,
                                        pattern=Orbit(turns=1, exit=PatternExit(
                                            alt_ft=20000.0, change="last_leg")))),
     "phase 3 (waypoint), `pattern` (orbit): the `exit` climb of 17000 ft over its last circle"),
])
def test_validate_names_the_rule_a_mission_breaks(mission, reason):
    with pytest.raises(ConfigError) as caught:
        validate(mission)
    assert caught.value.reason.startswith(reason)
    with pytest.raises(ConfigError):
        build(mission, tau_i=1.0)


def test_validate_checks_the_defaults(tmp_path):
    mission = _model(tmp_path, AIRBORNE)
    mission.defaults.bank_angle_deg = 90.0
    with pytest.raises(ConfigError, match="`bank_angle_deg` must be below 90"):
        validate(mission, name="draft")


# --------------------------------------------------------------------------
# Runway references (#152)
# --------------------------------------------------------------------------

from ins_sim.config.checks import read_mission_text  # noqa: E402
from ins_sim.config.mission import RunwayRef  # noqa: E402


def test_a_runway_start_is_kept_as_a_reference():
    mission = mission_from_dict(read_mission(default_trajectory_path()))
    assert mission.start == OnGround(runway=RunwayRef(airport="TJBQ", runway="08"))
    assert '    runway:\n      airport: TJBQ\n      runway: "08"\n' in dump_mission(mission)


def test_a_runway_elevation_is_kept_and_written():
    start = OnGround(runway=RunwayRef(airport="FR-0330", runway="15", elevation_ft=300.0))
    mission = _on_ground(ROLL, TAKEOFF)
    mission.start = start
    validate(mission)
    assert mission_from_dict(read_mission_text(dump_mission(mission))).start == start


@pytest.mark.parametrize("start, reason", [
    (OnGround(), "`start`, `on_ground` needs a `runway`"),
    (OnGround(site=Site(lat_deg=18.5, lon_deg=-67.0, elevation_ft=0.0, heading_deg=90.0),
              runway=RunwayRef(airport="TJBQ", runway="08")),
     "`start`, `on_ground`: give either a `runway` or"),
    (OnGround(runway=RunwayRef(airport="TJBQ", runway="8")), 'no runway "8" at TJBQ'),
])
def test_validate_checks_the_start(start, reason):
    mission = _on_ground(ROLL, TAKEOFF)
    mission.start = start
    with pytest.raises(ConfigError, match=re.escape(reason)):
        validate(mission)


def test_an_unquoted_runway_number_keeps_its_leading_zero():
    # YAML reads `runway: 07` as 7; the model keeps the table's "07", so the
    # mission is written back quoted and reads back the same.
    text = Path(default_trajectory_path()).read_text(encoding="utf-8").replace(
        '{airport: TJBQ, runway: "08"}', "{airport: EDDS, runway: 07}")
    mission = mission_from_dict(read_mission_text(text))
    assert mission.start.runway == RunwayRef(airport="EDDS", runway="07")
    assert mission_from_dict(read_mission_text(dump_mission(mission))) == mission


# --------------------------------------------------------------------------
# Landing (#162)
# --------------------------------------------------------------------------

LANDINGS = """format: 2
start:
  airborne: {lat_deg: 18.6, lon_deg: -67.3, alt_ft: 3000, heading_deg: 90, speed_kt: 180}
simulation_time: {dt_s: 0.1}
phases:
  - type: landing
    runway: {airport: TJBQ, runway: 8}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 125}
    after_touchdown: touch_and_go
  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}
  - type: landing
    label: Field
    site: {lat_deg: 18.49, lon_deg: -67.13, elevation_ft: 237, heading_deg: 80}
    approach: {final_length_nm: 6, glide_path_deg: 3.2, speed_kt: 140,
               threshold_crossing_height_ft: 55}
    touchdown: {distance_m: 450, speed_kt: 120}
    rollout_decel_mps2: 1.5
    assess: {decision_height_ft: 250}
"""


def test_landings_and_their_defaults(tmp_path):
    first, field = _model(tmp_path, LANDINGS).phases[::2]
    # The model keeps the runway reference, as the file gives it, and
    # leaves out the threshold the reader looked up.
    assert first == Landing(runway=RunwayRef(airport="TJBQ", runway="08"),
                            approach=Approach(speed_kt=140.0), touchdown=Touchdown(speed_kt=125.0),
                            after_touchdown="touch_and_go")
    assert first.approach == Approach(final_length_nm=5.0, glide_path_deg=3.0, speed_kt=140.0,
                                      threshold_crossing_height_ft=50.0)
    assert first.touchdown.distance_m == 400.0 and first.assess is None
    assert field == Landing(
        site=Site(lat_deg=18.49, lon_deg=-67.13, elevation_ft=237.0, heading_deg=80.0),
        approach=Approach(final_length_nm=6.0, glide_path_deg=3.2, speed_kt=140.0,
                          threshold_crossing_height_ft=55.0),
        touchdown=Touchdown(distance_m=450.0, speed_kt=120.0), rollout_decel_mps2=1.5,
        assess=LandingAssessment(decision_height_ft=250.0), label="Field")
    assert field.after_touchdown == "stop"
    assert field.assess.elevation_limit_deg is None         # the mission's `defaults` give it


def test_the_models_landing_defaults_are_the_readers():
    from ins_sim.config.checks import AFTER_TOUCHDOWN, LANDING_LIMITS, LANDING_SECTIONS
    for cls, name in ((Approach, "approach"), (Touchdown, "touchdown")):
        defaults = {f.name: (None if f.default is MISSING else f.default) for f in fields(cls)}
        assert defaults == LANDING_SECTIONS[name]
    # A landing leaves its limits to the mission's defaults.
    assert {f.name for f in fields(LandingAssessment)} == set(LANDING_LIMITS)
    assert LandingAssessment() == LandingAssessment(**dict.fromkeys(LANDING_LIMITS))
    assert Landing.__dataclass_fields__["after_touchdown"].default == AFTER_TOUCHDOWN[0]


def test_landings_round_trip(tmp_path):
    mission = _model(tmp_path, LANDINGS)
    text = dump_mission(mission)
    assert ("  - type: landing\n    runway:\n      airport: TJBQ\n      runway: \"08\"\n"
            "    approach:\n      final_length_nm: 5.0\n      glide_path_deg: 3.0\n"
            "      speed_kt: 140.0\n      threshold_crossing_height_ft: 50.0\n"
            "    touchdown:\n      distance_m: 400.0\n      speed_kt: 125.0\n"
            "    after_touchdown: touch_and_go\n") in text
    assert _reread(tmp_path, mission) == mission
    validate(mission)


def test_mission_wide_landing_limits_round_trip(tmp_path):
    limits = "defaults: {decision_height_ft: 230, azimuth_limit_deg: 4, elevation_limit_deg: 1}\n"
    mission = _model(tmp_path, LANDINGS + limits)
    assert mission.defaults == Defaults(decision_height_ft=230.0, azimuth_limit_deg=4.0,
                                        elevation_limit_deg=1.0)
    assert _reread(tmp_path, mission) == mission


def test_a_landing_is_flown_to_touchdown(tmp_path):
    # The approach and the flare are flown, down to touching down at the
    # aim point; the rollout comes next.
    from ins_sim.trajectory.kinematics import _rhumb_line
    only_the_first = LANDINGS.split("  - {type: takeoff")[0].replace("touch_and_go", "end")
    truth = build(_model(tmp_path, only_the_first), tau_i=1.0).truth
    threshold = find_runway("TJBQ", "08")
    bearing, dist = _rhumb_line(threshold.lat_deg, threshold.lon_deg,
                                np.degrees(truth.L_b[-1]), np.degrees(truth.lambda_b[-1]))
    assert dist == pytest.approx(400.0, abs=1.0)
    assert bearing == pytest.approx(threshold.heading_deg, abs=0.1)
    assert truth.h_b[-1] == pytest.approx(threshold.elevation_ft * 0.3048, abs=0.1)


def test_a_sortie_with_a_touch_and_go_and_a_stop_is_flown(tmp_path):
    # Touch and go at TJBQ 08, take off, then land at the field and stop
    truth = build(_model(tmp_path, LANDINGS), tau_i=1.0).truth
    assert np.linalg.norm(truth.v_eb_n[-1]) == 0.0
    assert truth.h_b[-1] == pytest.approx(237.0 * 0.3048, abs=1e-6)
    assert truth.h_b.min() > find_runway("TJBQ", "08").elevation_ft * 0.3048 - 0.1
