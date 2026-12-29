"""Reading and checking mission and IMU-spec YAML files (#23)."""

import re
from pathlib import Path

import numpy as np
import pytest

from ins_sim.config import default_imu_spec_path, default_trajectory_path
from ins_sim.config.checks import ConfigError, read_imu_spec, read_mission, read_mission_text
from ins_sim.sensors.imu import load_imu_spec
from ins_sim.trajectory.kinematics import build_trajectory

MISSION = Path(default_trajectory_path()).read_text(encoding="utf-8")
IMU = Path(default_imu_spec_path()).read_text(encoding="utf-8")

# The packaged mission is format 2. Its format 1 twin, kept as a fixture,
# has `departure` in place of `start` and a heading on the ground roll and
# takeoff.
MISSION_2 = MISSION
MISSION_1 = (Path(__file__).parents[1] / "fixtures" / "bqn_departure_format1.yaml").read_text(
    encoding="utf-8")
# The start of the format 1 file, whose phases are the packaged mission's.
FORMAT_1_SITE = ("    lat_deg: 18.4949\n    lon_deg: -67.1294\n"
                 "    elevation_ft: 237.0\n    heading_deg: 82.0\n")


def _with_start(body):
    """The packaged mission with its `on_ground` block replaced."""
    return re.sub(r"  on_ground:\n(    .*\n)+", "  on_ground:\n" + body, MISSION, count=1)



def _write(tmp_path, text, name="bqn_copy.yaml"):
    path = tmp_path / name
    path.write_text(text, encoding="utf-8")
    return path


def _line_of(text, pattern):
    """The 1-based line of the first match of a regex."""
    return text[:re.search(pattern, text, re.M).start()].count("\n") + 1


def _error(read, tmp_path, text):
    with pytest.raises(ConfigError) as caught:
        read(_write(tmp_path, text))
    return caught.value


def test_the_packaged_files_pass():
    assert read_mission(default_trajectory_path(), need_dt=True)["phases"]
    assert read_imu_spec(default_imu_spec_path())["gyro"]


def test_a_mission_without_phases_says_so(tmp_path):
    error = _error(read_mission, tmp_path, MISSION.replace("phases:", "legs:"))
    assert str(error) == "bqn_copy.yaml: no `phases:` list found"
    assert isinstance(error, ValueError)


def test_a_syntax_error_gives_its_line(tmp_path):
    text = MISSION.replace("simulation_time:", "simulation_time: : x", 1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"^simulation_time:")
    assert str(error).startswith(f"bqn_copy.yaml, line {error.line}: YAML syntax error:")


def test_a_missing_key_names_the_phase_and_suggests_the_misspelling(tmp_path):
    text = re.sub(r"(type:\s+climb[\s\S]*?)speed_kt", r"\1speed_kts", MISSION, count=1)
    error = _error(read_mission, tmp_path, text)
    line = _line_of(text, r"type:\s+climb")
    assert str(error) == (f"bqn_copy.yaml, line {line}: phase 3 (climb) has no "
                          "`speed_kt` (is `speed_kts` a misspelling of it?)")


def test_text_where_a_number_belongs(tmp_path):
    text = re.sub(r"(run_length_m:\s*)[\d.]+", r"\1long", MISSION, count=1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"run_length_m:")
    assert error.reason == "phase 1 (ground_roll): `run_length_m` must be a number, not 'long'"


@pytest.mark.parametrize("edit, reason", [
    (lambda t: re.sub(r"type:(\s+)climb", r"type:\1clmb", t, count=1),
     "phase 3 has an unknown type 'clmb'"),
    (lambda t: re.sub(r"(type:\s+climb\s+pitch_deg:\s+)[\d.]+", r"\g<1>0", t, count=1),
     "phase 3 (climb): `pitch_deg` must not be 0"),
    (lambda t: re.sub(r"type:(\s+)ground_roll", r"type:\1takeoff", t, count=1),
     "the first phase must be a 'ground_roll'"),
    (lambda t: re.sub(r"type:(\s+)takeoff", r"type:\1ground_roll", t, count=1),
     "phase 2 (ground_roll): a 'ground_roll' must be the first phase, or come straight after "
     "a 'landing' with `after_touchdown: stop`"),
    (lambda t: re.sub(r"direction:(\s+)\w+", r"direction:\1sideways", t, count=1),
     "`direction` must be right or left, not 'sideways'"),
    (lambda t: re.sub(r"turns:(\s+)\d+", r"turns:\g<1>1.5", t, count=1),
     "`turns` must be a whole number, not 1.5"),
])
def test_mission_rules(tmp_path, edit, reason):
    text = edit(MISSION)
    assert text != MISSION
    assert reason in _error(read_mission, tmp_path, text).reason


# Both formats have these phases; the packaged mission's second waypoint and
# its speed ramp give a speed.
@pytest.mark.parametrize("source", [MISSION_1, MISSION_2], ids=["format 1", "format 2"])
@pytest.mark.parametrize("value", ["0", "-10.0"])
@pytest.mark.parametrize("ptype, key", [
    ("ground_roll", "run_length_m"), ("ground_roll", "speed_final_kt"),
    ("takeoff", "speed_kt"), ("takeoff", "duration_s"), ("climb", "speed_kt"),
    ("waypoint", "speed_kt"), ("speed_ramp", "duration_s"),
    ("speed_ramp", "speed_end_kt"), ("speed_ramp", "speed_end_mach"),
])
def test_speeds_lengths_and_durations_must_be_above_0(tmp_path, source, value, ptype, key):
    """These used to divide by zero, or fly a phase of no length (#271)."""
    def edit(phase):
        phase = re.sub(rf"^    {key}:.*\n", "", phase, flags=re.M)
        if key.startswith("speed_end"):
            phase = re.sub(r"^    speed_end_\w+:.*\n", "", phase, flags=re.M)
        return re.sub(r"\n", f"\n    {key}: {value}\n", phase, count=1)
    head, *phases = re.split(r"(?=^  - type:)", source, flags=re.M)
    i = next(i for i, p in enumerate(phases) if re.match(rf"  - type:\s+{ptype}\b", p))
    phases[i] = edit(phases[i])
    text = head + "".join(phases)
    error = _error(read_mission, tmp_path, text)
    assert error.reason == (f"phase {i + 1} ({ptype}): `{key}` must be above 0, "
                            f"not {float(value) if '.' in value else int(value)!r}")
    assert error.line == _line_of(text, rf"^    {key}: {re.escape(value)}$")


@pytest.mark.parametrize("key, bad, good, rule", [
    ("lat_deg", (90.5, -95.5), (89.99, -89.99), "between -90 and 90"),
    ("lon_deg", (180.5, -180.5), (180, -180), "between -180 and 180"),
])
@pytest.mark.parametrize("where", ["departure", "on_ground", "airborne", "waypoint", "landing"])
def test_positions_must_be_on_the_globe(tmp_path, where, key, bad, good, rule):
    """A latitude of 95 deg used to be flown, and a start at a pole, at 21 g (#271).

    A pole is allowed when the mission is flown in wander axes (#280).
    """
    source = {"departure": MISSION_1, "on_ground": _with_start(FORMAT_1_SITE),
              "airborne": AIRBORNE, "waypoint": MISSION,
              "landing": LANDINGS}[where]
    at = {"waypoint": "type:\\s+waypoint", "landing": "site:"}.get(where, f"{where}:")

    def with_value(value):
        text, n = re.subn(rf"({at}[\s\S]*?{key}:\s*)[-\d.]+", rf"\g<1>{value}", source, count=1)
        assert n == 1
        return text
    for value in bad:
        text = with_value(value)
        error = _error(read_mission, tmp_path, text)
        assert error.reason.endswith(f"`{key}` must be {rule}, not {value}")
        assert str(value) in text.splitlines()[error.line - 1]
    for value in good:
        read_mission(_write(tmp_path, with_value(value)))
    if key == "lat_deg":
        for value in (90, -90):
            error = _error(read_mission, tmp_path, with_value(value))
            assert f"`lat_deg` {value} is at a pole" in error.reason
            assert 'nav_frame="wander"' in error.reason
            read_mission(_write(tmp_path, with_value(value)), nav_frame="wander")


def test_format_description_and_labels_are_read(tmp_path):
    text = re.sub(r"^name:", "description: >\n  A short sortie.\nname:", MISSION_2,
                  count=1, flags=re.M)
    text = re.sub(r"type:(\s+)climb", r"type:\1climb\n    label: Up to cruise", text, count=1)
    data = read_mission(_write(tmp_path, text))
    assert data["format"] == 2
    assert data["description"] == "A short sortie.\n"
    assert [p.get("label") for p in data["phases"]][:3] == [None, None, "Up to cruise"]


@pytest.mark.parametrize("marked", [False, True])
def test_a_format_1_file_reads_the_same_as_its_format_2_twin(tmp_path, marked):
    # Without `format`, a file is format 1; read_mission returns format 2.
    assert "format" not in MISSION_1
    text = re.sub(r"^name:", "format: 1\nname:", MISSION_1, count=1, flags=re.M) if marked else MISSION_1
    one = read_mission(_write(tmp_path, text, "one.yaml"))
    two = read_mission(_write(tmp_path, _with_start(FORMAT_1_SITE), "two.yaml"))
    assert one == two
    assert one["format"] == 2 and "departure" not in one


def test_defaults_are_read_and_filled_in(tmp_path):
    text = MISSION_2.replace("  bank_angle_deg: 25.0", "  bank_angle_deg: 30\n  max_climb_angle_deg: 12", 1)
    assert read_mission(_write(tmp_path, text))["defaults"] == {
        "bank_angle_deg": 30, "max_climb_angle_deg": 12, "max_descent_angle_deg": 6.0, "path": "rhumb",
        "decision_height_ft": 200.0, "azimuth_limit_deg": None, "elevation_limit_deg": 0.7}
    text = re.sub(r"^defaults:\n(?:[ \t]+.*\n)+", "", MISSION_2, flags=re.M)
    assert "defaults" not in text
    assert read_mission(_write(tmp_path, text))["defaults"] == {
        "bank_angle_deg": 25.0, "max_climb_angle_deg": 15.0, "max_descent_angle_deg": 6.0, "path": "rhumb",
        "decision_height_ft": 200.0, "azimuth_limit_deg": None, "elevation_limit_deg": 0.7}


def test_format_1_without_a_bank_angle_gets_the_default(tmp_path):
    text = re.sub(r"^[ \t]+nav_bank_angle_deg:.*\n", "", MISSION_1, flags=re.M)
    assert read_mission(_write(tmp_path, text))["defaults"]["bank_angle_deg"] == 25.0


def test_a_format_1_bank_angle_becomes_the_default(tmp_path):
    text = re.sub(r"(nav_bank_angle_deg:\s+)25\.0", r"\g<1>30.0", MISSION_1, count=1)
    assert read_mission(_write(tmp_path, text))["defaults"]["bank_angle_deg"] == 30.0


@pytest.mark.parametrize("value, reason", [
    ("0", "`departure`: `nav_bank_angle_deg` must be above 0, not 0"),
    ("90", "`departure`: `nav_bank_angle_deg` must be below 90, not 90"),
    ("-10", "`departure`: `nav_bank_angle_deg` must be above 0, not -10"),
])
def test_a_bad_format_1_bank_angle_gives_its_line(tmp_path, value, reason):
    text = re.sub(r"(nav_bank_angle_deg:\s+)25\.0", rf"\g<1>{value}", MISSION_1, count=1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"nav_bank_angle_deg:")
    assert error.reason == reason


@pytest.mark.parametrize("bank", [25.0, 30.0])
def test_the_default_bank_angle_is_flown(tmp_path, bank):
    # A leg at right angles to the runway, and no loiter, which sets its own bank.
    text = f"""format: 2
start:
  on_ground: {{lat_deg: 18.0, lon_deg: -67.0, elevation_ft: 0.0, heading_deg: 90.0}}
defaults:
  bank_angle_deg: {bank}
simulation_time:
  dt_s: 0.1
phases:
  - {{type: ground_roll, run_length_m: 1500.0, speed_final_kt: 150.0}}
  - {{type: takeoff, pitch_deg: 5.0, speed_kt: 250.0, duration_s: 10.0}}
  - {{type: climb, pitch_deg: 5.0, speed_kt: 250.0, to_altitude_ft: 5000.0}}
  - {{type: waypoint, lat_deg: 18.3, lon_deg: -66.7, alt_ft: 5000.0}}
"""
    truth = build_trajectory(str(_write(tmp_path, text))).truth
    assert np.degrees(np.abs(truth.euler_nb[:, 0])).max() == pytest.approx(bank, abs=0.2)


@pytest.mark.parametrize("value, reason", [
    ("0", "`defaults`: `bank_angle_deg` must be above 0, not 0"),
    ("90", "`defaults`: `bank_angle_deg` must be below 90, not 90"),
    ("steep", "`defaults`: `bank_angle_deg` must be a number, not 'steep'"),
])
def test_a_bad_default_gives_its_line(tmp_path, value, reason):
    text = MISSION_2.replace("  bank_angle_deg: 25.0", f"  bank_angle_deg: {value}", 1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"^  bank_angle_deg:")
    assert error.reason == reason


@pytest.mark.parametrize("edit, at, reason", [
    (lambda t: t.replace("simulation_time:", "defaults: {bank_angle_deg: 30}\nsimulation_time:", 1),
     r"^defaults:", "`defaults:` needs `format: 2`; a format 1 mission sets its bank angle "
                    "in `departure:`"),
    (lambda t: re.sub(r"(type:\s+takeoff\s+heading_deg:\s+)82\.0", r"\g<1>90.0", t, count=1),
     r"heading_deg: 90.0", "phase 2 (takeoff): `heading_deg` 90.0 differs from the ground "
                           "roll's 82.0; a takeoff holds the runway heading"),
    (lambda t: re.sub(r"(  - type:\s+takeoff)", r"  - {type: speed_ramp, duration_s: 5, "
                                                  r"speed_end_kt: 160}\n\n\1", t, count=1),
     r"type:\s+takeoff", "phase 3 (takeoff): a 'takeoff' must come straight after a 'ground_roll'"),
])
def test_format_1_rules_for_converting(tmp_path, edit, at, reason):
    text = edit(MISSION_1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, at)
    assert error.reason.startswith(reason)


@pytest.mark.parametrize("value", ["3", "0", "two", "true", "1.5", "1.0", "2.0"])
def test_an_unknown_format_gives_its_line(tmp_path, value):
    text = re.sub(r"^name:", f"format: {value}\nname:", MISSION_1, count=1, flags=re.M)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"^format:")
    assert error.reason.startswith("`format` must be 1 or 2, not ")


def test_a_description_must_be_text(tmp_path):
    text = re.sub(r"^name:", "description: [a, b]\nname:", MISSION, count=1, flags=re.M)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"^description:")
    assert error.reason == "the mission: `description` must be text, not ['a', 'b']"


def test_a_label_must_be_text(tmp_path):
    text = re.sub(r"type:(\s+)climb", r"type:\1climb\n    label: 42", MISSION, count=1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"label: 42")
    assert error.reason == "phase 3 (climb): `label` must be text, not 42"


def test_an_error_quotes_the_phase_label(tmp_path):
    text = re.sub(r"type:(\s+)climb([\s\S]*?)speed_kt", r"type:\1climb\n    label: Hold\2speed_kts",
                  MISSION, count=1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"type:\s+climb")
    assert error.reason == ('phase 3 (climb "Hold") has no `speed_kt` '
                            "(is `speed_kts` a misspelling of it?)")


@pytest.mark.parametrize("label, named", [
    ('""', "phase 3 (climb)"),
    ('"   "', "phase 3 (climb)"),
    ("|\n      Up to\n      cruise", 'phase 3 (climb "Up to cruise")'),
])
def test_a_blank_or_multiline_label_keeps_the_message_on_one_line(tmp_path, label, named):
    text = re.sub(r"type:(\s+)climb([\s\S]*?)speed_kt", rf"type:\1climb\n    label: {label}\2speed_kts",
                  MISSION, count=1)
    error = _error(read_mission, tmp_path, text)
    assert error.reason.startswith(f"{named} has no `speed_kt`")
    assert "\n" not in str(error)


AIRBORNE = """format: 2
start:
  airborne:
    lat_deg: 18.5
    lon_deg: -67.0
    alt_ft: 5000.0
    heading_deg: 90.0
    speed_kt: 250.0
simulation_time:
  dt_s: 0.1
phases:
  - type: waypoint
    lat_deg: 18.5
    lon_deg: -66.8
    alt_ft: 5000.0
"""


def test_an_airborne_start_is_read(tmp_path):
    data = read_mission(_write(tmp_path, AIRBORNE))
    assert data["start"]["airborne"]["speed_kt"] == 250.0


def test_an_airborne_start_sets_the_altitude_for_a_mach_speed(tmp_path):
    # The start's `alt_ft` fixes the speed of sound, as a climb would.
    text = AIRBORNE.replace("  - type: waypoint",
                            "  - {type: speed_ramp, duration_s: 20, speed_end_mach: 0.5}\n"
                            "  - type: waypoint")
    assert read_mission(_write(tmp_path, text))["phases"][0]["speed_end_mach"] == 0.5


@pytest.mark.parametrize("edit, at, reason", [
    (lambda t: t.replace("start:", "departure: {lat_deg: 18.5, lon_deg: -67.0, alt_ft: 0}\nstart:"),
     r"^departure:", "format 2 starts at `start:`, not `departure:`"),
    (lambda t: t.replace("  on_ground:\n", "  airborne: {}\n  on_ground:\n"),
     r"^start:", "`start:` must hold one of `on_ground` or `airborne`, not `on_ground` and `airborne`"),
    (lambda t: t.replace("  on_ground:\n", "  on_groud:\n"),
     r"^start:", "`start:` must hold one of `on_ground` or `airborne`, not neither "
                 "(is `on_groud` a misspelling of it?)"),
    (lambda t: t.replace("  on_ground:\n", "  airborn:\n"),
     r"^start:", "`start:` must hold one of `on_ground` or `airborne`, not neither "
                 "(is `airborn` a misspelling of it?)"),
    (lambda t: _with_start(FORMAT_1_SITE.replace("    elevation_ft: 237.0\n", "")),
     r"^  on_ground:", "`start`, `on_ground` has no `elevation_ft`"),
    (lambda t: re.sub(r"(type:\s+ground_roll\n)", r"\1    heading_deg: 83.0\n", t, count=1),
     r"heading_deg: 83.0", "phase 1 (ground_roll): format 2 takes the heading from `start`"),
    (lambda t: re.sub(r"(type:\s+takeoff\n)", r"\1    heading_deg: 83.0\n", t, count=1),
     r"heading_deg: 83.0", "phase 2 (takeoff): format 2 takes the heading from `start`"),
    (lambda t: re.sub(r"type:(\s+)ground_roll", r"type:\1takeoff", t, count=1),
     r"type:\s+takeoff", "the first phase must be a 'ground_roll'"),
    (lambda t: re.sub(r"(  - type:\s+takeoff)", r"  - {type: speed_ramp, duration_s: 5, speed_end_kt: 160}\n\n\1",
                      t, count=1),
     r"type:\s+takeoff", "phase 3 (takeoff): a 'takeoff' must come straight after a 'ground_roll'"),
])
def test_format_2_start_rules(tmp_path, edit, at, reason):
    text = edit(MISSION_2)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, at)
    assert error.reason.startswith(reason)


def test_format_1_has_no_start(tmp_path):
    text = MISSION_1.replace("simulation_time:", "start: {}\nsimulation_time:", 1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"^start:")
    assert error.reason == "`start:` needs `format: 2`; a format 1 mission starts at `departure:`"


@pytest.mark.parametrize("edit, at, reason", [
    (lambda t: t.replace("  - type: waypoint", "  - {type: ground_roll, run_length_m: 1800, "
                                               "speed_final_kt: 150}\n  - type: waypoint"),
     r"type: ground_roll", "phase 1 (ground_roll): a mission with an airborne start can't "
                           "begin with a 'ground_roll'"),
    (lambda t: t + "  - {type: ground_roll, run_length_m: 1800, speed_final_kt: 150}\n",
     r"type: ground_roll", "phase 2 (ground_roll): a 'ground_roll' must be the first phase, "
                           "or come straight after a 'landing'"),
    (lambda t: t.replace("speed_kt: 250.0", "speed_kt: 0"),
     r"speed_kt: 0", "`start`, `airborne`: `speed_kt` must be above 0, not 0"),
    (lambda t: t.replace("  - type: waypoint", "  - {type: takeoff, pitch_deg: 10, speed_kt: 250, "
                                               "duration_s: 20}\n  - type: waypoint"),
     r"type: takeoff", "phase 1 (takeoff): a 'takeoff' must come straight after a 'ground_roll'"),
])
def test_airborne_start_rules(tmp_path, edit, at, reason):
    text = edit(AIRBORNE)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, at)
    assert error.reason.startswith(reason)


def test_format_2_flies_the_same_truth_as_format_1(tmp_path):
    one = build_trajectory(str(_write(tmp_path, MISSION_1, "one.yaml")), tau_i=1.0).truth
    two = build_trajectory(str(_write(tmp_path, _with_start(FORMAT_1_SITE), "two.yaml")),
                           tau_i=1.0).truth
    for name in ("L_b", "lambda_b", "h_b", "v_eb_n", "euler_nb"):
        np.testing.assert_array_equal(getattr(two, name), getattr(one, name))


def test_the_time_step_is_required_only_without_one_of_its_own(tmp_path):
    text = re.sub(r"\n\s+dt_s:.*", "", MISSION, count=1)
    path = _write(tmp_path, text)
    read_mission(path)
    with pytest.raises(ConfigError, match="`simulation_time` has no `dt_s`"):
        read_mission(path, need_dt=True)


@pytest.mark.parametrize("edit, reason", [
    (lambda t: t.replace("repeatability_ug", "repeatabilty_ug"),
     "`accel` has no `repeatability_ug` (is `repeatabilty_ug` a misspelling of it?)"),
    (lambda t: re.sub(r"(bias_tau_s:\s*)[\d.e+]+", r"\g<1>0", t, count=1),
     "`gyro`: `bias_tau_s` must be above 0, not 0"),
    (lambda t: re.sub(r"(bias_instab_ug:\s*)[\d.e+]+", r"\g<1>-3", t, count=1),
     "`accel`: `bias_instab_ug` must be 0 or more, not -3"),
    (lambda t: t.replace("gyro:", "gyros:"), "no `gyro:` section found"),
])
def test_imu_spec_rules(tmp_path, edit, reason):
    text = edit(IMU)
    assert text != IMU
    assert _error(read_imu_spec, tmp_path, text).reason.startswith(reason)


def test_the_loaders_report_the_same_errors(tmp_path):
    with pytest.raises(ConfigError, match="no `phases:` list found"):
        build_trajectory(str(_write(tmp_path, MISSION.replace("phases:", "legs:"))), tau_i=1.0)
    with pytest.raises(ConfigError, match="must be above 0"):
        load_imu_spec(str(_write(tmp_path, re.sub(
            r"(bias_tau_s:\s*)[\d.e+]+", r"\g<1>0", IMU, count=1), "imu.yaml")))


def test_an_unreadable_or_empty_file(tmp_path):
    with pytest.raises(ConfigError, match="missing.yaml: the file can't be read"):
        read_mission(tmp_path / "missing.yaml")
    with pytest.raises(ConfigError, match="bqn_copy.yaml: the file is empty"):
        read_mission(_write(tmp_path, ""))


@pytest.mark.parametrize("value", [".nan", ".inf", "-.inf"])
def test_non_finite_numbers_are_rejected(tmp_path, value):
    text = re.sub(r"(bias_tau_s:\s*)[\d.e+]+", rf"\g<1>{value}", IMU, count=1)
    assert _error(read_imu_spec, tmp_path, text).reason.startswith(
        "`gyro`: `bias_tau_s` must be a finite number")
    text = re.sub(r"turns:(\s+)\d+", rf"turns:\g<1>{value}", MISSION, count=1)
    assert "`turns` must be a finite number" in _error(read_mission, tmp_path, text).reason


@pytest.mark.parametrize("value", ["[climb]", "{a: 1}", "3"])
def test_a_type_that_is_not_text_is_unknown(tmp_path, value):
    text = re.sub(r"type:(\s+)climb", rf"type:\g<1>{value}", MISSION, count=1)
    assert "phase 3 has an unknown type" in _error(read_mission, tmp_path, text).reason


def test_an_unhashable_key_is_a_yaml_error_with_its_line(tmp_path):
    text = MISSION.replace("simulation_time:", "? [a, b]\n: 1\nsimulation_time:", 1)
    error = _error(read_mission, tmp_path, text)
    assert error.reason == "YAML syntax error: found unhashable key"
    assert error.line == _line_of(text, r"^\? \[a, b\]")


@pytest.mark.parametrize("source, key", [(MISSION, "pattern"), (MISSION_1, "loiter")])
def test_an_empty_pattern_or_loiter_means_none(tmp_path, source, key):
    text = re.sub(key + r":[^\n]*\n(?:\s{6,}\S[^\n]*\n)+", key + ":\n", source, count=1)
    assert text != source
    path = _write(tmp_path, text)
    assert read_mission(path)["phases"][3].get("pattern") is None
    build_trajectory(str(path), tau_i=5.0)


def test_an_empty_alignment_means_no_alignment_error(tmp_path):
    text = re.sub(r"^alignment:[^\n]*\n(?:[ \t]+\S[^\n]*\n)+", "alignment:\n", IMU,
                  count=1, flags=re.M)
    assert text != IMU
    spec = load_imu_spec(str(_write(tmp_path, text, "imu.yaml")))
    assert spec.align_tilt_std == 0.0 and spec.align_heading_std == 0.0


def test_a_file_that_is_not_utf8_still_loads(tmp_path):
    text = MISSION.replace("phases:", "# heading 270° from the runway\nphases:", 1)
    path = tmp_path / "windows.yaml"
    path.write_bytes(text.encode("cp1252"))
    with pytest.raises(UnicodeDecodeError):
        path.read_bytes().decode("utf-8")
    assert read_mission(path)["phases"]
    build_trajectory(str(path), tau_i=5.0)


@pytest.mark.parametrize("value", ["0", "auto"])
def test_dt_s_is_checked_only_without_a_time_step(tmp_path, value):
    text = re.sub(r"(dt_s:\s*)[\d.]+", rf"\g<1>{value}", MISSION, count=1)
    assert text != MISSION
    path = _write(tmp_path, text)
    read_mission(path)
    build_trajectory(str(path), tau_i=5.0)
    with pytest.raises(ConfigError, match="`simulation_time`: `dt_s` must be"):
        read_mission(path, need_dt=True)


# --------------------------------------------------------------------------
# Reading text (#147)
# --------------------------------------------------------------------------

_REPO = Path(__file__).resolve().parents[2]
_MISSION_FILES = [Path(default_trajectory_path()), *sorted(
    (_REPO / "docs" / "examples" / "missions").glob("*.yaml")), *sorted(
    p for p in (_REPO / "tests" / "fixtures").glob("*.yaml")
    if re.search(r"^phases:", p.read_text(encoding="utf-8"), re.M))]


@pytest.mark.parametrize("path", _MISSION_FILES, ids=lambda p: p.name)
@pytest.mark.parametrize("need_dt", [False, True])
def test_text_and_file_read_the_same(path, need_dt):
    text = path.read_text(encoding="utf-8")
    assert read_mission_text(text, path.name, need_dt=need_dt) == read_mission(path, need_dt=need_dt)


_BROKEN = {
    "syntax error": lambda: MISSION.replace("simulation_time:", "simulation_time: : x", 1),
    "missing key, with a hint": lambda: re.sub(r"(type:\s+climb[\s\S]*?)speed_kt",
                                               r"\1speed_kts", MISSION, count=1),
    "text for a number": lambda: re.sub(r"(run_length_m:\s*)[\d.]+", r"\1long", MISSION, count=1),
    "unknown type": lambda: re.sub(r"type:(\s+)climb", r"type:\1clmb", MISSION, count=1),
    "labelled phase": lambda: re.sub(r"type:(\s+)climb([\s\S]*?)speed_kt",
                                     r"type:\1climb\n    label: Hold\2speed_kts", MISSION, count=1),
    "bad format": lambda: re.sub(r"^format: 2", "format: 3", MISSION, flags=re.M),
    "both starts": lambda: MISSION.replace("  on_ground:\n", "  airborne: {}\n  on_ground:\n"),
    "format 1 takeoff heading": lambda: re.sub(r"(type:\s+takeoff\s+heading_deg:\s+)82\.0",
                                               r"\g<1>90.0", MISSION_1, count=1),
    "no phases": lambda: MISSION.replace("phases:", "legs:"),
    "no time step": lambda: re.sub(r"\n\s+dt_s:.*", "", MISSION, count=1),
    "empty": lambda: "",
    "not a mapping": lambda: "- just\n- a list\n",
}


@pytest.mark.parametrize("case", _BROKEN)
def test_text_and_file_give_the_same_errors(tmp_path, case):
    text = _BROKEN[case]()
    path = _write(tmp_path, text, "draft.yaml")
    with pytest.raises(ConfigError) as from_file:
        read_mission(path, need_dt=True)
    with pytest.raises(ConfigError) as from_text:
        read_mission_text(text, "draft.yaml", need_dt=True)
    assert str(from_text.value) == str(from_file.value)
    assert from_text.value.line == from_file.value.line


def test_text_errors_are_named_mission_yaml_by_default():
    with pytest.raises(ConfigError) as caught:
        read_mission_text("")
    assert str(caught.value) == "mission.yaml: the file is empty"


def test_text_may_start_with_a_byte_order_mark():
    assert read_mission_text("\ufeff" + MISSION) == read_mission_text(MISSION)


@pytest.mark.parametrize("name", ["Plan A / B", "unsaved/draft", "C:\\plans\\draft", "/"])
def test_a_text_name_is_kept_as_given(name):
    with pytest.raises(ConfigError) as caught:
        read_mission_text("", name)
    assert str(caught.value) == f"{name}: the file is empty"


# --------------------------------------------------------------------------
# Runway references in the start (#152)
# --------------------------------------------------------------------------

from ins_sim.config.runways import find_runway  # noqa: E402

def _site_of(end, elevation_ft=None):
    return {"lat_deg": end.lat_deg, "lon_deg": end.lon_deg,
            "elevation_ft": end.elevation_ft if elevation_ft is None else elevation_ft,
            "heading_deg": end.heading_deg}


def test_a_runway_start_is_read_as_its_site():
    start = read_mission_text(MISSION)["start"]["on_ground"]
    assert start["runway"] == {"airport": "TJBQ", "runway": "08"}
    assert {k: start[k] for k in ("lat_deg", "lon_deg", "elevation_ft", "heading_deg")} == \
        _site_of(find_runway("TJBQ", "08"))


@pytest.mark.parametrize("body", [
    '    runway: {airport: tjbq, runway: "08"}\n',
    "    runway: {airport: TJBQ, runway: 26}\n",          # YAML reads 26 as a number
])
def test_runway_idents_ignore_case_and_may_be_numbers(body):
    start = read_mission_text(_with_start(body))["start"]["on_ground"]
    assert start["heading_deg"] in (72.0, 252.0)


@pytest.mark.parametrize("ident", ["07", '"07"', "'07'"])
def test_runway_07_is_found_quoted_or_not(ident):
    # YAML reads an unquoted 07 as the number 7 (octal); the two-digit ident is tried.
    body = f"    runway: {{airport: EDDS, runway: {ident}}}\n"
    start = read_mission_text(_with_start(body))["start"]["on_ground"]
    assert start["heading_deg"] == find_runway("EDDS", "07").heading_deg


def test_a_runway_number_found_as_written_is_not_padded():
    # 00AN has a runway "3" and no "03"; its elevation is not in the table.
    body = "    runway: {airport: 00AN, runway: 3, elevation_ft: 100}\n"
    start = read_mission_text(_with_start(body))["start"]["on_ground"]
    assert start["heading_deg"] == find_runway("00AN", "3").heading_deg


def test_a_quoted_single_digit_is_matched_exactly(tmp_path):
    text = _with_start("    runway: {airport: EDDS, runway: '7'}\n")
    error = _error(read_mission, tmp_path, text)
    assert error.reason.startswith('`start`, `on_ground`, `runway`: no runway "7" at EDDS')


def test_a_runway_without_an_elevation_takes_one_from_the_reference():
    body = '    runway: {airport: FR-0330, runway: "15", elevation_ft: 300}\n'
    start = read_mission_text(_with_start(body))["start"]["on_ground"]
    assert {k: start[k] for k in ("lat_deg", "lon_deg", "elevation_ft", "heading_deg")} == \
        _site_of(find_runway("FR-0330", "15"), elevation_ft=300)


@pytest.mark.parametrize("body, at, reason", [
    ('    runway: {airport: TJBX, runway: "08"}\n', r"runway: \{",
     '`start`, `on_ground`, `runway`: no airport "TJBX" in the runway table (did you mean TJBQ'),
    ("    runway: {airport: TJBQ, runway: 7}\n", r"runway: \{",
     '`start`, `on_ground`, `runway`: no runway "7" at TJBQ in the runway table; '
     "its runways are 08, 26"),
    ("    runway:\n      airport: TJBQ\n      runway: '8'\n", r"runway: '8'",
     '`start`, `on_ground`, `runway`: no runway "8" at TJBQ'),
    ("    runway:\n      airport: TJBX\n      runway: '08'\n", r"airport: TJBX",
     '`start`, `on_ground`, `runway`: no airport "TJBX"'),
    ("    runway: {airport: TJBQ}\n", r"runway: \{", "`start`, `on_ground`, `runway` has no `runway`"),
    ('    runway: {airprot: TJBQ, runway: "08"}\n', r"runway: \{",
     "`start`, `on_ground`, `runway` has no `airport` (is `airprot` a misspelling of it?)"),
    ("    runway: TJBQ 08\n", r"runway: TJBQ", "`start`, `on_ground`, `runway` must be a mapping"),
    ("    runway: {airport: TJBQ, runway: 8.0}\n", r"runway: \{",
     "`start`, `on_ground`, `runway`: `runway` must be an ident such as \"08\", not 8.0"),
    ('    runway: {airport: "", runway: "08"}\n', r"runway: \{",
     "`start`, `on_ground`, `runway`: `airport` must be an ident such as TJBQ"),
    ('    runwy: {airport: TJBQ, runway: "08"}\n', r"^  on_ground:",
     "`start`, `on_ground` needs a `runway`, or `lat_deg`, `lon_deg`, `elevation_ft` and "
     "`heading_deg` (is `runwy` a misspelling of it?)"),
    ('    runway: {airport: TJBQ, runway: "08"}\n    heading_deg: 72\n', r"heading_deg: 72",
     "`start`, `on_ground`: give either a `runway` or `heading_deg` and the other site keys, "
     "not both"),
    ('    runway: {airport: TJBQ, runway: "08", elevation_ft: 240}\n', r"runway: \{",
     "`start`, `on_ground`, `runway`: the runway table gives TJBQ 08 an elevation of 237 ft, "
     "so remove `elevation_ft` here"),
    ('    runway: {airport: FR-0330, runway: "15"}\n', r"runway: \{",
     "`start`, `on_ground`, `runway`: the runway table has no elevation for FR-0330 15, "
     "so give `elevation_ft`"),
    ('    runway: {airport: FR-0330, runway: "15", elevation_ft: high}\n', r"runway: \{",
     "`start`, `on_ground`, `runway`: `elevation_ft` must be a number"),
])
def test_runway_reference_rules(tmp_path, body, at, reason):
    text = _with_start(body)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, at)
    assert error.reason.startswith(reason)


def test_a_runway_start_flies_the_same_truth_as_its_site(tmp_path):
    end = find_runway("TJBQ", "08")
    site = "".join(f"    {k}: {v!r}\n" for k, v in _site_of(end).items())
    by_runway = build_trajectory(str(_write(tmp_path, MISSION, "runway.yaml")), tau_i=1.0).truth
    by_site = build_trajectory(str(_write(tmp_path, _with_start(site), "site.yaml")), tau_i=1.0).truth
    for name in ("L_b", "lambda_b", "h_b", "v_eb_n", "euler_nb"):
        np.testing.assert_array_equal(getattr(by_runway, name), getattr(by_site, name))
    assert by_runway.L_b[0] == pytest.approx(np.radians(end.lat_deg))
    assert np.degrees(by_runway.euler_nb[0, 2]) % 360 == pytest.approx(end.heading_deg)


# --------------------------------------------------------------------------
# Patterns: orbit (#154), racetrack (#155), exit (#156), figure-eight (#158), raster (#159)
# and leg times (#160)
# --------------------------------------------------------------------------

_ORBIT = ("    pattern:\n      type:           orbit\n      turns:          5\n"
          "      direction:      right\n      bank_angle_deg: 30.0\n")


def _with_orbit(body):
    """The packaged mission with its first orbit replaced."""
    assert _ORBIT in MISSION
    return MISSION.replace(_ORBIT, body, 1)


@pytest.mark.parametrize("body, at, reason", [
    ("    loiter: {n_turns: 5, bank_angle_deg: 30.0}\n", r"loiter:",
     "phase 4 (waypoint): format 2 circles with `pattern: {type: orbit, turns: ...}` in place "
     "of `loiter`"),
    ("    pattern: orbit\n", r"pattern: orbit", "phase 4 (waypoint): `pattern` must be a mapping"),
    ("    pattern: {turns: 5}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` has no `type`; the types are orbit, racetrack, "
     "figure_eight and raster"),
    ("    pattern: {type: spiral, turns: 5}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` has an unknown type 'spiral'; the types are orbit, "
     "racetrack, figure_eight and raster"),
    ("    pattern: {type: orbit}\n", r"pattern: \{", "phase 4 (waypoint), `pattern` (orbit) has no `turns`"),
    ("    pattern: {type: orbit, turn: 5}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit) has no `turns` (is `turn` a misspelling of it?)"),
    ("    pattern: {type: orbit, turns: 0}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit): `turns` must be above 0"),
    ("    pattern: {type: orbit, turns: 5, bank_angle_deg: 0}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit): `bank_angle_deg` must be above 0"),
    ("    pattern: {type: orbit, turns: 5, bank_angle_deg: 90}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit): `bank_angle_deg` must be below 90"),
    # Racetrack (#155)
    ("    pattern: {type: racetrack}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (racetrack) has no `laps`"),
    ("    pattern: {type: racetrack, lap: 2}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (racetrack) has no `laps` (is `lap` a misspelling of it?)"),
    ("    pattern: {type: racetrack, laps: 1.5}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (racetrack): `laps` must be a whole number"),
    ("    pattern: {type: racetrack, laps: 2, inbound_course_deg: east}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (racetrack): `inbound_course_deg` must be a number"),
    ("    pattern:\n      type: racetrack\n      laps: 2\n      leg_time_min: 1\n"
     "      leg_length_nm: 5\n", r"leg_length_nm",
     "phase 4 (waypoint), `pattern` (racetrack): give `leg_time_min` or `leg_length_nm`, not both"),
    ("    pattern: {type: racetrack, laps: 2, leg_time_min: 0}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (racetrack): `leg_time_min` must be above 0"),
    ("    pattern: {type: racetrack, laps: 2, leg_length_nm: -4}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (racetrack): `leg_length_nm` must be above 0"),
    ("    pattern: {type: racetrack, laps: 2, turns: 3}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (racetrack): `turns` must be right or left, not 3"),
    # Figure-eight (#158)
    ("    pattern: {type: figure_eight}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (figure_eight) has no `loops`"),
    ("    pattern: {type: figure_eight, loop: 2}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (figure_eight) has no `loops` (is `loop` a misspelling of it?)"),
    ("    pattern: {type: figure_eight, loops: 0}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (figure_eight): `loops` must be above 0"),
    ("    pattern: {type: figure_eight, loops: 2, axis_deg: north}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (figure_eight): `axis_deg` must be a number"),
    ("    pattern: {type: figure_eight, loops: 2, first_turn: up}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (figure_eight): `first_turn` must be right or left, not 'up'"),
    ("    pattern: {type: figure_eight, loops: 1, exit: {alt_ft: 7000, change: last_leg}}\n",
     r"pattern: \{", "phase 4 (waypoint), `pattern` (figure_eight): the `exit` descent of 8000 ft "
     "over its last circle, 12.3 NM, is 6.1°"),
    # Raster (#159)
    ("    pattern: {type: raster, line_length_nm: 4, line_spacing_m: 900}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (raster) has no `lines`"),
    ("    pattern: {type: raster, lines: 4, line_spacing_m: 900}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (raster) has no `line_length_nm`"),
    ("    pattern: {type: raster, lines: 4, line_length_nm: 4, line_spacing: 900}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (raster) has no `line_spacing_m` (is `line_spacing` a "
     "misspelling of it?)"),
    ("    pattern: {type: raster, lines: 2.5, line_length_nm: 4, line_spacing_m: 900}\n",
     r"pattern: \{", "phase 4 (waypoint), `pattern` (raster): `lines` must be a whole number"),
    ("    pattern: {type: raster, lines: 4, line_length_nm: 0, line_spacing_m: 900}\n",
     r"pattern: \{", "phase 4 (waypoint), `pattern` (raster): `line_length_nm` must be above 0"),
    ("    pattern: {type: raster, lines: 4, line_length_nm: 4, line_spacing_m: -900}\n",
     r"pattern: \{", "phase 4 (waypoint), `pattern` (raster): `line_spacing_m` must be above 0"),
    ("    pattern: {type: raster, lines: 4, line_length_nm: 4, line_spacing_m: 900, "
     "track_deg: west}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (raster): `track_deg` must be a number"),
    ("    pattern: {type: raster, lines: 4, line_length_nm: 4, line_spacing_m: 900, "
     "first_turn: back}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (raster): `first_turn` must be right or left, not 'back'"),
    ("    pattern: {type: raster, lines: 4, line_length_nm: 1, line_spacing_m: 900, "
     "exit: {alt_ft: 7000, change: last_leg}}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (raster): the `exit` descent of 8000 ft over its last line, "
     "1.0 NM, is 52.8°"),
    ("    pattern: {type: raster, lines: 4, line_length_nm: 1, line_spacing_m: 900, "
     "exit: {alt_ft: 7000}}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (raster): the `exit` descent of 8000 ft over its lines, "
     "4.0 NM, is 18.2°"),
    # Legs long enough to roll level between the turns (#160). The waypoint
    # flies at 250 kt, so 10 s is 0.694 NM, given as 0.70 NM.
    ("    pattern:\n      type: racetrack\n      laps: 2\n      leg_length_nm: 0.5\n",
     r"leg_length_nm", "phase 4 (waypoint), `pattern` (racetrack): a leg of 0.50 NM takes 7.2 s "
     "at 250 kt; it must take at least 10 s, 0.70 NM, so the aircraft rolls level between the "
     "turns"),
    ("    pattern:\n      type: racetrack\n      laps: 2\n      leg_time_min: 0.1\n",
     r"leg_time_min", "phase 4 (waypoint), `pattern` (racetrack): a leg of 0.42 NM takes 6.0 s "
     "at 250 kt"),
    # Sped up by its exit, a leg time flown at the waypoint's speed is
    # flown faster, in under 10 s.
    ("    pattern:\n      type: racetrack\n      laps: 2\n      leg_time_min: 0.2\n"
     "      exit: {speed_kt: 350}\n", r"leg_time_min",
     "phase 4 (waypoint), `pattern` (racetrack): a leg of 0.83 NM takes 8.5 s at 350 kt; it "
     "must take at least 10 s, 0.98 NM"),
    # The error names the waypoint by its label.
    ("    label: Survey box\n"
     "    pattern: {type: raster, lines: 3, line_length_nm: 0.5, line_spacing_m: 900}\n",
     r"pattern: \{", 'phase 4 (waypoint "Survey box"), `pattern` (raster): a line of 0.50 NM '
     "takes 7.2 s at 250 kt; it must take at least 10 s, 0.70 NM, so the aircraft rolls level "
     "between the turns"),
    # Exit (#156)
    ("    pattern: {type: orbit, turns: 5, exit: 5}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit): `exit` must be a mapping of keys"),
    ("    pattern: {type: orbit, turns: 5, exit: {change: spread}}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit), `exit` needs `alt_ft` or `speed_kt`"),
    ("    pattern: {type: orbit, turns: 5, exit: {altft: 9000}}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit), `exit` needs `alt_ft` or `speed_kt` (is `altft` a "
     "misspelling of it?)"),
    ("    pattern: {type: orbit, turns: 5, exit: {speed_kt: 0}}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit), `exit`: `speed_kt` must be above 0"),
    ("    pattern: {type: orbit, turns: 5, exit: {alt_ft: 9000, change: gradual}}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit), `exit`: `change` must be spread or last_leg, not "
     "'gradual'"),
    # The waypoint flies at 15,000 ft and 250 kt, so a 30-degree circle is 9.9 NM.
    ("    pattern:\n      type: orbit\n      turns: 5\n      bank_angle_deg: 30\n      exit:\n"
     "        alt_ft: 8000\n        change: last_leg\n", r"alt_ft: 8000",
     "phase 4 (waypoint), `pattern` (orbit): the `exit` descent of 7000 ft over its last circle, "
     "9.9 NM, is 6.6°, steeper than `defaults.max_descent_angle_deg` (6°)"),
    ("    pattern: {type: orbit, turns: 5, bank_angle_deg: 30, exit: {alt_ft: 32000, "
     "change: last_leg}}\n", r"pattern: \{",
     "phase 4 (waypoint), `pattern` (orbit): the `exit` climb of 17000 ft over its last circle, "
     "9.9 NM, is 15.8°, steeper than `defaults.max_climb_angle_deg` (15°)"),
    ("    pattern: {type: racetrack, laps: 1, leg_length_nm: 2, exit: {alt_ft: 3000}}\n",
     r"pattern: \{", "phase 4 (waypoint), `pattern` (racetrack): the `exit` descent of 12000 ft "
     "over its laps, 16.3 NM, is 6.9°"),
    ("    pattern: {type: racetrack, laps: 2, exit: {alt_ft: 12000, change: last_leg}}\n",
     r"pattern: \{", "phase 4 (waypoint), `pattern` (racetrack): the `exit` descent of 3000 ft "
     "over its last leg, 4.2 NM, is 6.8°"),
])
def test_pattern_rules(tmp_path, body, at, reason):
    text = _with_orbit(body)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, at)
    assert error.reason.startswith(reason)


@pytest.mark.parametrize("leg_nm, passes", [("0.69", False), ("0.70", True)])
def test_the_shortest_leg_an_error_gives_passes(tmp_path, leg_nm, passes):
    # At 250 kt the shortest leg is 0.694 NM; the error gives 0.70, which
    # passes, and 0.69 fails without claiming to take 10.0 s.
    text = _with_orbit("    pattern:\n      type: racetrack\n      laps: 2\n"
                       f"      leg_length_nm: {leg_nm}\n")
    if passes:
        read_mission(_write(tmp_path, text))
    else:
        assert "takes 9.9 s at 250 kt" in _error(read_mission, tmp_path, text).reason


def test_format_1_has_no_pattern(tmp_path):
    text = MISSION_1.replace("    loiter:", "    pattern: {type: orbit, turns: 1}\n    loiter:", 1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"pattern:")
    assert error.reason.startswith("phase 4 (waypoint): `pattern` needs `format: 2`")


@pytest.mark.parametrize("bank", ["0.0", "90.0"])
def test_a_format_1_loiter_bank_angle_is_checked(tmp_path, bank):
    # The loiter becomes an orbit, so it keeps an orbit's limits.
    text = MISSION_1.replace("      bank_angle_deg: 30.0\n", f"      bank_angle_deg: {bank}\n", 1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, rf"bank_angle_deg: {bank}")
    assert error.reason.startswith("phase 4 (waypoint), `loiter`: `bank_angle_deg` must be")


def test_a_format_1_loiter_reads_as_an_orbit():
    phase = read_mission(Path(__file__).parents[1] / "fixtures" / "bqn_departure_format1.yaml")["phases"][3]
    assert "loiter" not in phase
    assert phase["pattern"] == {"type": "orbit", "turns": 5, "direction": "right",
                                "bank_angle_deg": 30.0}


def test_an_orbit_without_a_bank_angle_flies_the_default(tmp_path):
    # Defaults of 30 deg, and the first orbit's 30 deg left out: the same truth.
    with_bank = MISSION.replace("bank_angle_deg: 25.0", "bank_angle_deg: 30.0", 1)
    without = with_bank.replace(_ORBIT, _ORBIT.replace("      bank_angle_deg: 30.0\n", ""), 1)
    assert without != with_bank
    one = build_trajectory(str(_write(tmp_path, with_bank, "one.yaml")), tau_i=1.0).truth
    two = build_trajectory(str(_write(tmp_path, without, "two.yaml")), tau_i=1.0).truth
    for name in ("L_b", "lambda_b", "h_b", "v_eb_n", "euler_nb"):
        np.testing.assert_array_equal(getattr(two, name), getattr(one, name))


@pytest.mark.parametrize("body", [
    # Just inside the limits of the cases above.
    "    pattern: {type: orbit, turns: 5, bank_angle_deg: 30, exit: {alt_ft: 9000, "
    "change: last_leg}}\n",
    "    pattern: {type: racetrack, laps: 1, leg_length_nm: 2, exit: {alt_ft: 5000}}\n",
    "    pattern: {type: orbit, turns: 5, exit: {speed_kt: 200}}\n",      # no climb to check
    "    pattern: {type: orbit, turns: 5, exit:}\n",                      # empty: no change
])
def test_a_gentle_exit_reads(tmp_path, body):
    read_mission(_write(tmp_path, _with_orbit(body)))


@pytest.mark.parametrize("waypoint_speed, climb_speed, steep", [
    ("    speed_kt: 250.0\n", "250.0", False),
    ("    speed_kt: 150.0\n", "250.0", True),
    ("", "150.0", True),            # no speed_kt: the climb's speed
    ("", "250.0", False),
])
def test_the_exit_angle_uses_the_speed_at_the_waypoint(tmp_path, waypoint_speed, climb_speed,
                                                       steep):
    # A racetrack's legs are timed and its turns banked, so its length
    # grows with its speed: 8000 ft is 3.7 deg over a lap at 250 kt, but
    # 8.0 deg at 150 kt. Without a speed_kt, the waypoint keeps the speed
    # of the phase before it.
    text = _with_orbit("    pattern: {type: racetrack, laps: 1, exit: {alt_ft: 7000}}\n")
    text = text.replace("    speed_kt: 250.0\n", waypoint_speed, 1)
    text = text.replace("speed_kt:       250.0\n    to_altitude_ft",
                        f"speed_kt:       {climb_speed}\n    to_altitude_ft", 1)
    if steep:
        assert "the `exit` descent of 8000 ft over its laps" in _error(read_mission, tmp_path,
                                                                      text).reason
    else:
        read_mission(_write(tmp_path, text))



# --------------------------------------------------------------------------
# Landing (#162)
# --------------------------------------------------------------------------

# A sortie with each kind of landing: a touch and go on TJBQ 08 with every
# default, a full stop there with every key given, then a stop-and-go, and
# a landing at a site that ends the mission.
LANDINGS = """format: 2
start:
  airborne: {lat_deg: 18.6, lon_deg: -67.3, alt_ft: 3000, heading_deg: 90, speed_kt: 180}
simulation_time: {dt_s: 0.1}
phases:
  - type: landing
    label: Touch and go
    runway: {airport: TJBQ, runway: "08"}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 125}
    after_touchdown: touch_and_go
  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}
  - {type: climb, pitch_deg: 8, speed_kt: 180, to_altitude_ft: 3000}
  - type: landing
    label: Full stop
    runway: {airport: TJBQ, runway: "08"}
    approach:
      final_length_nm: 6
      glide_path_deg: 3.2
      speed_kt: 140
      threshold_crossing_height_ft: 55
    touchdown:
      distance_m: 450
      speed_kt: 125
    rollout_decel_mps2: 1.5
    assess:
      decision_height_ft: 250
  - {type: ground_roll, run_length_m: 1500, speed_final_kt: 150}
  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}
  - type: landing
    label: Field
    site: {lat_deg: 18.49, lon_deg: -67.13, elevation_ft: 237, heading_deg: 80}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 120}
    after_touchdown: end
"""

_FIELD_SITE = "    site: {lat_deg: 18.49, lon_deg: -67.13, elevation_ft: 237, heading_deg: 80}\n"
_FULL_STOP = r"type: landing\n    label: Full stop"
_FIELD = r"type: landing\n    label: Field"


def test_a_sortie_with_landings_is_read(tmp_path):
    from ins_sim.config.runways import find_runway
    data = read_mission(_write(tmp_path, LANDINGS))
    end = find_runway("TJBQ", "08")
    # A runway's threshold is put in `site`, so the builder reads one either way.
    assert data["phases"][0]["site"] == {"lat_deg": end.lat_deg, "lon_deg": end.lon_deg,
                                         "elevation_ft": end.elevation_ft,
                                         "heading_deg": end.heading_deg,
                                         "length_ft": end.length_ft}
    assert data["phases"][6]["site"]["elevation_ft"] == 237


@pytest.mark.parametrize("edit", [
    lambda t: t.replace("    after_touchdown: end\n", ""),           # stop, the default, last
    lambda t: t.replace("      decision_height_ft: 250\n", ""),      # an empty `assess`
    lambda t: t + "defaults: {decision_height_ft: 230, azimuth_limit_deg: 4}\n",
    lambda t: t.replace("distance_m: 450", "distance_m: 370"),       # just hard enough
    lambda t: t.replace("distance_m: 450", "distance_m: 510"),       # starts on the threshold
])
def test_landing_variants_that_pass(tmp_path, edit):
    read_mission(_write(tmp_path, edit(LANDINGS)))


@pytest.mark.parametrize("edit, at, reason", [
    # Where it lands
    (lambda t: t.replace(_FIELD_SITE, ""), _FIELD,
     'phase 7 (landing "Field") needs a `runway` or a `site`'),
    (lambda t: t.replace("    site: {", "    sites: {"), _FIELD,
     'phase 7 (landing "Field") needs a `runway` or a `site` (is `sites` a misspelling of it?)'),
    (lambda t: t.replace('    runway: {airport: TJBQ, runway: "08"}\n    approach:\n',
                         '    runway: {airport: TJBQ, runway: "08"}\n    site: {lat_deg: 1}\n'
                         '    approach:\n'),
     r"site: \{lat_deg: 1\}", 'phase 4 (landing "Full stop"): give a `runway` or a `site`, '
                              "not both"),
    (lambda t: t.replace(", heading_deg: 80}", "}"), r"site: \{lat_deg: 18.49",
     'phase 7 (landing "Field"), `site` has no `heading_deg`'),
    (lambda t: t.replace('runway: {airport: TJBQ, runway: "08"}', 'runway: {airport: TJBQ, '
                         'runway: "09"}', 1), r'runway: "09"',
     'phase 1 (landing "Touch and go"), `runway`: '),
    # The approach
    (lambda t: t.replace("    approach: {speed_kt: 140}\n    touchdown: {speed_kt: 120}",
                         "    touchdown: {speed_kt: 120}"), _FIELD,
     'phase 7 (landing "Field") has no `approach`; it needs at least `speed_kt`'),
    (lambda t: t.replace("    approach: {speed_kt: 140}\n    touchdown: {speed_kt: 120}",
                         "    approach: {final_length_nm: 5}\n    touchdown: {speed_kt: 120}"),
     r"approach: \{final_length_nm: 5\}",
     'phase 7 (landing "Field"), `approach` has no `speed_kt`'),
    (lambda t: t.replace("final_length_nm: 6", "final_length_nm: 0"), r"final_length_nm: 0",
     'phase 4 (landing "Full stop"), `approach`: `final_length_nm` must be above 0'),
    (lambda t: t.replace("glide_path_deg: 3.2", "glide_path_deg: 0"), r"glide_path_deg: 0",
     'phase 4 (landing "Full stop"), `approach`: `glide_path_deg` must be above 0'),
    (lambda t: t.replace("glide_path_deg: 3.2", "glide_path_deg: 7"), r"glide_path_deg: 7",
     'phase 4 (landing "Full stop"), `approach`: a `glide_path_deg` of 7° is steeper than '
     "`defaults.max_descent_angle_deg` (6°)"),
    (lambda t: t.replace("threshold_crossing_height_ft: 55", "threshold_crossing_height_ft: -5"),
     r"threshold_crossing_height_ft: -5", 'phase 4 (landing "Full stop"), `approach`: '
     "`threshold_crossing_height_ft` must be 0 or more"),
    # The touchdown
    (lambda t: t.replace("      speed_kt: 125\n", "      speed_kt: 150\n"), r"speed_kt: 150",
     'phase 4 (landing "Full stop"), `touchdown`: a `speed_kt` of 150 is faster than the '
     "approach's 140; the flare slows down"),
    (lambda t: t.replace("distance_m: 450", "distance_m: -1"), r"distance_m: -1",
     'phase 4 (landing "Full stop"), `touchdown`: `distance_m` must be 0 or more'),
    (lambda t: t.replace("distance_m: 450", "distance_m: 350"), r"distance_m: 350",
     'phase 4 (landing "Full stop"), `touchdown`: at a `distance_m` of 350 the flare would '
     "pull 0.20 g, more than 0.15 g; touch down 368 to 512 m past the threshold"),
    (lambda t: t.replace("distance_m: 450", "distance_m: 280"), r"distance_m: 280",
     'phase 4 (landing "Full stop"), `touchdown`: at a `distance_m` of 280 the flare can\'t '
     "reach it from the glide path, which meets the runway 300 m past the threshold; touch "
     "down 368 to 512 m past the threshold"),
    (lambda t: t.replace("distance_m: 450", "distance_m: 600"), r"distance_m: 600",
     'phase 4 (landing "Full stop"), `touchdown`: at a `distance_m` of 600 the flare would '
     "start 123 m before the threshold; touch down 368 to 512 m past the threshold"),
    (lambda t: t.replace("threshold_crossing_height_ft: 55", "threshold_crossing_height_ft: 0"),
     r"distance_m: 450", 'phase 4 (landing "Full stop"), `touchdown`: no flare fits this '
     "approach: from the glide path it would have to start before the threshold or pull more "
     "than 0.15 g; raise the `threshold_crossing_height_ft`, or slow the approach"),
    (lambda t: t.replace("      speed_kt: 125\n", "      speed_kt: 20\n"), r"speed_kt: 20\n",
     'phase 4 (landing "Full stop"), `touchdown`: at a `speed_kt` of 20, a touchdown sinking '
     "at 2 ft/s is as steep as the glide path, so there is no flare to fly"),
    (lambda t: t.replace("    touchdown: {speed_kt: 120}\n", "    touchdown: {}\n"),
     r"touchdown: \{\}", 'phase 7 (landing "Field"), `touchdown` has no `speed_kt`'),
    # The assessment
    (lambda t: t.replace("decision_height_ft: 250", "decision_height_ft: 50"),
     r"decision_height_ft: 50", 'phase 4 (landing "Full stop"), `assess`: the '
     "`decision_height_ft` of 50 ft must be above the threshold crossing height, 55 ft"),
    (lambda t: t.replace("decision_height_ft: 250", "decision_height_ft: 3000"),
     r"decision_height_ft: 3000", 'phase 4 (landing "Full stop"), `assess`: at a '
     "`decision_height_ft` of 3000 ft the gate is 8.67 NM from the threshold, beyond the final "
     "of 6 NM"),
    (lambda t: t.replace("decision_height_ft: 250\n", "decision_height_ft: 250\n"
                                                      "      azimuth_limit_deg: 0\n"),
     r"azimuth_limit_deg: 0", 'phase 4 (landing "Full stop"), `assess`: `azimuth_limit_deg` '
     "must be above 0"),
    (lambda t: t.replace("decision_height_ft: 250\n", "decision_height_ft: 250\n"
                                                      "      elevation_limit_deg: 90\n"),
     r"elevation_limit_deg: 90", 'phase 4 (landing "Full stop"), `assess`: '
     "`elevation_limit_deg` must be below 90"),
    (lambda t: t + "defaults: {decision_height_ft: 40}\n", r"type: landing\n    label: Touch",
     'phase 1 (landing "Touch and go"), `defaults`: the `decision_height_ft` of 40 ft must be '
     "above the threshold crossing height, 50 ft"),
    (lambda t: t.replace("      decision_height_ft: 250\n", "      azimuth_limit_deg: 5\n")
     + "defaults: {decision_height_ft: 54}\n", _FULL_STOP,        # not the `assess` line
     'phase 4 (landing "Full stop"), `defaults`: the `decision_height_ft` of 54 ft must be '
     "above the threshold crossing height, 55 ft"),
    (lambda t: t + "defaults: {azimuth_limit_deg: 90}\n", r"defaults: \{azimuth",
     "`defaults`: `azimuth_limit_deg` must be below 90"),
    (lambda t: t.replace("    assess:\n      decision_height_ft: 250\n", "    assess: strict\n"),
     r"assess: strict", 'phase 4 (landing "Full stop"): `assess` must be a mapping of keys'),
    # After touchdown, and what may follow
    (lambda t: t.replace("after_touchdown: end", "after_touchdown: bounce"),
     r"after_touchdown: bounce", 'phase 7 (landing "Field"): `after_touchdown` must be stop, '
     "touch_and_go or end, not 'bounce'"),
    (lambda t: t.replace("after_touchdown: touch_and_go\n", "after_touchdown: touch_and_go\n"
                                                            "    rollout_decel_mps2: 2\n"),
     r"rollout_decel_mps2: 2", 'phase 1 (landing "Touch and go"): `rollout_decel_mps2` is used '
     "only by `after_touchdown: stop`, not touch_and_go"),
    (lambda t: t.replace("rollout_decel_mps2: 1.5", "rollout_decel_mps2: 0"),
     r"rollout_decel_mps2: 0", 'phase 4 (landing "Full stop"): `rollout_decel_mps2` must be '
     "above 0"),
    (lambda t: t.replace("  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}\n"
                         "  - {type: climb", "  - {type: climb"),
     r"after_touchdown: touch_and_go", 'phase 1 (landing "Touch and go"): after a touch and go '
     "the next phase must be a 'takeoff', not a 'climb'"),
    (lambda t: t.replace("after_touchdown: end", "after_touchdown: touch_and_go"),
     r"after_touchdown: touch_and_go\n\Z", 'phase 7 (landing "Field"): after a touch and go the '
     "next phase must be a 'takeoff'"),
    (lambda t: t.replace("after_touchdown: touch_and_go", "after_touchdown: end"),
     r"after_touchdown: end", 'phase 1 (landing "Touch and go"): a landing with '
     "`after_touchdown: end` must be the last phase"),
    (lambda t: t.replace("  - {type: ground_roll, run_length_m: 1500, speed_final_kt: 150}\n", ""),
     _FULL_STOP, 'phase 4 (landing "Full stop"): after a landing that stops, only a '
     "'ground_roll' can follow, not a 'takeoff'"),
    (lambda t: t.replace("  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}\n"
                         "  - {type: climb", "  - {type: ground_roll, run_length_m: 1500, "
                         "speed_final_kt: 150}\n  - {type: climb"),
     r"after_touchdown: touch_and_go", 'phase 1 (landing "Touch and go"): after a touch and go '
     "the next phase must be a 'takeoff', not a 'ground_roll'"),
])
def test_landing_rules(tmp_path, edit, at, reason):
    text = edit(LANDINGS)
    assert text != LANDINGS
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, at)
    assert error.reason.startswith(reason), error.reason


def test_a_ground_roll_or_takeoff_after_another_phase_names_the_landings(tmp_path):
    text = LANDINGS.replace("  - {type: ground_roll, run_length_m: 1500, speed_final_kt: 150}\n"
                            "  - {type: takeoff", "  - {type: ground_roll, run_length_m: 1500, "
                            "speed_final_kt: 150}\n  - {type: climb, pitch_deg: 8, speed_kt: 180, "
                            "to_altitude_ft: 3000}\n  - {type: ground_roll, run_length_m: 1500, "
                            "speed_final_kt: 150}\n  - {type: takeoff")
    error = _error(read_mission, tmp_path, text)
    assert error.reason == ("phase 7 (ground_roll): a 'ground_roll' must be the first phase, or "
                            "come straight after a 'landing' with `after_touchdown: stop`")


def test_a_mach_ramp_after_a_landing_still_needs_a_climb(tmp_path):
    # The takeoff after a landing is like the first: no altitude is set
    # for the speed of sound until a climb or a waypoint. Here the sortie
    # starts on the ground, so only its landings come before the ramp.
    text = LANDINGS.replace(
        "  airborne: {lat_deg: 18.6, lon_deg: -67.3, alt_ft: 3000, heading_deg: 90, speed_kt: 180}",
        '  on_ground: {runway: {airport: TJBQ, runway: "08"}}').replace(
        "phases:\n", "phases:\n  - {type: ground_roll, run_length_m: 1500, speed_final_kt: 150}\n"
                     "  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}\n").replace(
        "  - {type: climb", "  - {type: speed_ramp, duration_s: 10, speed_end_mach: 0.3}\n"
                           "  - {type: climb")
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"speed_end_mach: 0.3")
    assert error.reason.startswith("phase 5 (speed_ramp): speed_end_mach needs an earlier "
                                   "'climb' or 'waypoint'")


@pytest.mark.parametrize("edit, at, reason", [
    (lambda t: t.replace("  - {type: takeoff, pitch_deg: 10, speed_kt: 160, duration_s: 20}\n"
                         "  - {type: climb", "  - {pitch_deg: 10, speed_kt: 160, duration_s: 20}\n"
                         "  - {type: climb", 1),
     r"\{pitch_deg: 10", "phase 2 has no `type`"),
    (lambda t: t.replace("  - {type: ground_roll, run_length_m: 1500", "  - {type: grond_roll, "
                         "run_length_m: 1500"),
     r"grond_roll", "phase 5 has an unknown type 'grond_roll'"),
])
def test_a_broken_phase_after_a_landing_is_reported_on_its_own_line(tmp_path, edit, at, reason):
    text = edit(LANDINGS)
    assert text != LANDINGS
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, at)
    assert error.reason.startswith(reason), error.reason


def test_format_1_has_no_landing(tmp_path):
    text = MISSION_1 + ("  - type: landing\n    site: {lat_deg: 18.49, lon_deg: -67.13, "
                        "elevation_ft: 237, heading_deg: 80}\n")
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"type: landing")
    assert error.reason.endswith("(landing): a 'landing' needs `format: 2`")


def _mach_ramp_at(alt_ft, label=""):
    """An airborne mission that starts with a Mach ramp at an altitude."""
    return AIRBORNE.replace("alt_ft: 5000", f"alt_ft: {alt_ft}", 1).replace(
        "  - type: waypoint", "  - {type: speed_ramp, duration_s: 20, speed_end_mach: 0.8"
                              f"{label}}}\n  - type: waypoint", 1)


@pytest.mark.parametrize("alt_ft, shown", [(65_617, "65,617"), (150_000, "150,000")])
def test_a_mach_number_above_the_modelled_atmosphere_is_an_error(tmp_path, alt_ft, shown):
    text = _mach_ramp_at(alt_ft, ", label: Dash")
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, "speed_end_mach")
    assert error.reason == (
        f'phase 1 (speed_ramp "Dash"): `speed_end_mach` can\'t be converted to a speed at {shown} '
        "ft, as the standard atmosphere is modelled only up to 65,616 ft; give `speed_end_kt` "
        "instead")


def test_a_mach_number_at_the_top_of_the_modelled_atmosphere_is_read(tmp_path):
    assert read_mission(_write(tmp_path, _mach_ramp_at(65_616)))


def test_a_mach_number_too_high_in_a_format_1_file_is_an_error(tmp_path):
    text, ramp = re.subn(r"alt_ft:( +)15000(\.0)?", r"alt_ft:\g<1>70000", MISSION_1)
    assert ramp
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, "speed_end_mach")
    assert "`speed_end_mach` can't be converted to a speed at 70,000 ft" in error.reason
