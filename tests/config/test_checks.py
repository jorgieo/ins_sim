"""Reading and checking mission and IMU-spec YAML files (#23)."""

import re
from pathlib import Path

import pytest

from ins_sim.config import default_imu_spec_path, default_trajectory_path
from ins_sim.config.checks import ConfigError, read_imu_spec, read_mission
from ins_sim.sensors.imu import load_imu_spec
from ins_sim.trajectory.kinematics import build_trajectory

MISSION = Path(default_trajectory_path()).read_text(encoding="utf-8")
IMU = Path(default_imu_spec_path()).read_text(encoding="utf-8")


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
    text = MISSION.replace("departure:", "departure: : x", 1)
    error = _error(read_mission, tmp_path, text)
    assert error.line == _line_of(text, r"^departure:")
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
     "phase 2 (ground_roll): only the first phase can be a 'ground_roll'"),
    (lambda t: re.sub(r"direction:(\s+)\w+", r"direction:\1sideways", t, count=1),
     "`direction` must be right or left, not 'sideways'"),
    (lambda t: re.sub(r"n_turns:(\s+)\d+", r"n_turns:\g<1>1.5", t, count=1),
     "`n_turns` must be a whole number, not 1.5"),
])
def test_mission_rules(tmp_path, edit, reason):
    text = edit(MISSION)
    assert text != MISSION
    assert reason in _error(read_mission, tmp_path, text).reason


def test_format_description_and_labels_are_read(tmp_path):
    text = re.sub(r"^name:", "format: 2\ndescription: >\n  A short sortie.\nname:", MISSION,
                  count=1, flags=re.M)
    text = re.sub(r"type:(\s+)climb", r"type:\1climb\n    label: Up to cruise", text, count=1)
    data = read_mission(_write(tmp_path, text))
    assert data["format"] == 2
    assert data["description"] == "A short sortie.\n"
    assert [p.get("label") for p in data["phases"]][:3] == [None, None, "Up to cruise"]


def test_a_file_without_format_is_format_1(tmp_path):
    assert "format" not in MISSION
    assert read_mission(_write(tmp_path, MISSION)).get("format", 1) == 1


@pytest.mark.parametrize("value", ["1", "2"])
def test_format_1_and_2_are_read(tmp_path, value):
    text = re.sub(r"^name:", f"format: {value}\nname:", MISSION, count=1, flags=re.M)
    assert read_mission(_write(tmp_path, text))["format"] == int(value)


@pytest.mark.parametrize("value", ["3", "0", "two", "true", "1.5", "1.0", "2.0"])
def test_an_unknown_format_gives_its_line(tmp_path, value):
    text = re.sub(r"^name:", f"format: {value}\nname:", MISSION, count=1, flags=re.M)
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
    text = re.sub(r"n_turns:(\s+)\d+", rf"n_turns:\g<1>{value}", MISSION, count=1)
    assert "`n_turns` must be a finite number" in _error(read_mission, tmp_path, text).reason


@pytest.mark.parametrize("value", ["[climb]", "{a: 1}", "3"])
def test_a_type_that_is_not_text_is_unknown(tmp_path, value):
    text = re.sub(r"type:(\s+)climb", rf"type:\g<1>{value}", MISSION, count=1)
    assert "phase 3 has an unknown type" in _error(read_mission, tmp_path, text).reason


def test_an_unhashable_key_is_a_yaml_error_with_its_line(tmp_path):
    text = MISSION.replace("departure:", "? [a, b]\n: 1\ndeparture:", 1)
    error = _error(read_mission, tmp_path, text)
    assert error.reason == "YAML syntax error: found unhashable key"
    assert error.line == _line_of(text, r"^\? \[a, b\]")


def test_an_empty_loiter_means_no_loiter(tmp_path):
    text = re.sub(r"loiter:[^\n]*\n(?:\s{6,}\S[^\n]*\n)+", "loiter:\n", MISSION, count=1)
    assert text != MISSION
    path = _write(tmp_path, text)
    read_mission(path)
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
