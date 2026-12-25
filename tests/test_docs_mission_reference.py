"""Keeps the mission reference in step with the mission model.

docs/reference/mission-yaml.md documents every key of a mission file. These
tests fail when a class of `ins_sim.config.mission` has a field that its
section's table doesn't list, when a table lists a key the model lacks or
another default, and when one of the page's YAML examples doesn't fly.
"""

import re
from dataclasses import MISSING, fields, is_dataclass
from pathlib import Path

import numpy as np
import pytest
import yaml

from ins_sim.config import mission as m
from ins_sim.config.checks import DEFAULTS, ROLLOUT_DECEL_MPS2, read_mission_text
from ins_sim.trajectory.kinematics import build_trajectory_from_config

PAGE = Path(__file__).resolve().parents[1] / "docs" / "reference" / "mission-yaml.md"
TEXT = PAGE.read_text(encoding="utf-8")

SECTIONS = {
    m.Defaults: "defaults", m.RunwayRef: "runway", m.Airborne: "airborne",
    m.GroundRoll: "ground_roll", m.Takeoff: "takeoff", m.Climb: "climb",
    m.Waypoint: "waypoint", m.SpeedRamp: "speed_ramp", m.Landing: "landing",
    m.Approach: "approach", m.Touchdown: "touchdown", m.LandingAssessment: "assess",
    m.Orbit: "orbit", m.Racetrack: "racetrack", m.FigureEight: "figure_eight",
    m.Raster: "raster", m.PatternExit: "exit",
}
PATTERNS = (m.Orbit, m.Racetrack, m.FigureEight, m.Raster)
# Defaults the model leaves as None, for the reader or builder to fill in.
FILLED_IN = {(m.Landing, "rollout_decel_mps2"): ROLLOUT_DECEL_MPS2,
             (m.Racetrack, "leg_time_min"): 1.0}


def _rows(heading):
    """The keys in the first table under a heading, each with its whole row."""
    body = re.search(rf"^#+ {heading}(?: \{{[^}}]*\}})?\n(.*?)(?=^#)", TEXT, re.S | re.M).group(1)
    table = re.search(r"(?:^\|.*\n)+", body, re.M).group(0)
    return dict(re.findall(r"^\| `(\w+)` (\|.*)$", table, re.M))


@pytest.mark.parametrize("cls", SECTIONS, ids=lambda cls: cls.__name__)
def test_each_section_lists_its_keys(cls):
    names = {f.name for f in fields(cls)} - {"label"}      # listed once, under Phases
    if cls in PATTERNS:
        names -= {"bank_angle_deg", "exit"}                # listed once, under Patterns
    assert set(_rows(SECTIONS[cls])) == names


def test_every_class_of_the_model_is_checked():
    model = {cls for name in m.__all__ if is_dataclass(cls := getattr(m, name))}
    # These three are checked in test_the_shared_tables_list_their_keys.
    assert model == set(SECTIONS) | {m.Mission, m.OnGround, m.Site}


def test_the_shared_tables_list_their_keys():
    assert set(_rows("Phases")) == {"type", "label"}
    assert set(_rows("Patterns")) == {"type", "bank_angle_deg", "exit"}
    assert set(_rows("on_ground")) == {"runway"} | {f.name for f in fields(m.Site)}
    assert set(_rows("Top level")) == {"format", "name", "description", "start", "defaults",
                                       "simulation_time", "phases"}
    assert set(_rows("simulation_time")) == {"dt_s"}


@pytest.mark.parametrize("cls", SECTIONS, ids=lambda cls: cls.__name__)
def test_each_default_is_the_code_s(cls):
    rows = _rows(SECTIONS[cls])
    for f in fields(cls):
        value = FILLED_IN.get((cls, f.name), f.default)
        if value is MISSING or value is None:
            continue
        shown = f"`{value}`" if isinstance(value, str) else f"{value:g}"
        # A table of optional keys has a Default column; others say "no, default ...".
        assert re.match(rf"\| (?:no, default )?{re.escape(shown)} \|", rows[f.name]), \
            f"{SECTIONS[cls]}.{f.name}: the page should give the default {shown}"
    if cls is m.Defaults:
        assert {f.name: f.default for f in fields(cls)} == DEFAULTS


def _examples():
    blocks = re.findall(r"^( *)```yaml\n(.*?)^ *```", TEXT, re.S | re.M)
    return [re.sub(rf"^{indent}", "", body, flags=re.M) for indent, body in blocks
            if "--8<--" not in body]


@pytest.mark.parametrize("example", _examples())
def test_each_example_flies(example):
    given = yaml.safe_load(example)
    start = {"airborne": {"lat_deg": 18.5, "lon_deg": -67.0, "alt_ft": 5000.0,
                          "heading_deg": 90.0, "speed_kt": 200.0}}
    ground = [{"type": "ground_roll", "run_length_m": 1200.0, "speed_final_kt": 140.0},
              {"type": "takeoff", "pitch_deg": 8.0, "speed_kt": 160.0, "duration_s": 8.0}]
    cruise = [{"type": "speed_ramp", "speed_end_kt": 180.0, "duration_s": 30.0}]
    doc = {"format": 2, "start": start, "simulation_time": {}, "phases": cruise}
    doc.update({"phases": given} if isinstance(given, list) else given)
    if doc["phases"][0]["type"] == "ground_roll":
        doc["start"] = {"on_ground": {"runway": {"airport": "TJBQ", "runway": "08"}}}
    elif "on_ground" in doc["start"]:
        doc["phases"] = ground + doc["phases"]
    cfg = read_mission_text(yaml.safe_dump(doc, sort_keys=False))
    truth, _, _ = build_trajectory_from_config(cfg, tau_i=1.0)
    assert truth.t[-1] > 10.0 and np.all(np.isfinite(truth.r_lb_l))
