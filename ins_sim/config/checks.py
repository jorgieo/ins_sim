"""Reading and checking mission and IMU-spec YAML files.

`read_mission` and `read_imu_spec` parse a file, check it against the
rules of the YAML references (docs/reference/mission-yaml.md and
imu-yaml.md), and return the parsed mapping. A problem raises
`ConfigError`, whose message names the file and, where it can, the line:

    bqn_copy.yaml, line 23: phase 4 (climb) has no `speed_kt`

A phase with a `label` is named by it too: ``phase 4 (waypoint "Hold")``.
`read_mission_text` reads and checks a mission given as text in the same
way, with line numbers counted from the text's first line.

`build_trajectory` and `load_imu_spec` read their files through these
functions, so the app, `main.py` and scripts all report mistakes the same
way.

Examples:
    >>> from ins_sim.config import default_imu_spec_path, default_trajectory_path
    >>> from ins_sim.config.checks import read_imu_spec, read_mission
    >>> len(read_mission(default_trajectory_path())["phases"]) > 0
    True
    >>> sorted(read_imu_spec(default_imu_spec_path()))[:2]
    ['accel', 'alignment']
"""

import difflib
import math
from pathlib import Path

import yaml

from ins_sim.core.atmosphere import ISA_TOP, mach_to_speed

#: The required keys of each phase type, in the order the reference lists them.
PHASE_KEYS = {
    "ground_roll": ("heading_deg", "run_length_m", "speed_final_kt"),
    "takeoff": ("heading_deg", "pitch_deg", "speed_kt", "duration_s"),
    "climb": ("pitch_deg", "speed_kt", "to_altitude_ft"),
    "waypoint": ("lat_deg", "lon_deg", "alt_ft"),
    "speed_ramp": ("duration_s",),
    "landing": (),              # its keys are checked by `_check_landing`
}
#: The required speeds, lengths and durations of the phases, which must be above 0.
_PHASE_ABOVE_ZERO = {"run_length_m", "speed_final_kt", "speed_kt", "duration_s"}

_IMU_SECTIONS = {
    "gyro": ("arw_deg_per_rt_hr", "bias_instab_deg_per_hr", "bias_tau_s",
             "repeatability_deg_per_hr"),
    "accel": ("vrw_m_per_s_per_rt_hr", "bias_instab_ug", "bias_tau_s",
              "repeatability_ug"),
}
_IMU_OPTIONAL = {
    "gyro": ("scale_factor_ppm", "misalignment_urad"),
    "accel": ("scale_factor_ppm", "misalignment_urad"),
    "alignment": ("tilt_std_deg", "heading_std_deg"),
    "baro": ("scale_factor_pct", "bias_m", "drift_m", "drift_tau_s",
             "noise_m_per_rt_hz"),
}
_ABOVE_ZERO = {"bias_tau_s", "drift_tau_s"}

#: The keys of each kind of format 2 `start`, all required, except that an
#: `on_ground` start can give a `runway` from the runway table in their place.
START_KEYS = {
    "on_ground": ("lat_deg", "lon_deg", "elevation_ft", "heading_deg"),
    "airborne": ("lat_deg", "lon_deg", "alt_ft", "heading_deg", "speed_kt"),
}
#: The gate and limits a landing is judged by, and their values when neither
#: the landing's `assess` nor the mission's `defaults` gives them. The azimuth
#: limit's, None, is a localizer's width at the gate, worked out per landing.
LANDING_LIMITS = {"decision_height_ft": 200.0, "azimuth_limit_deg": None,
                  "elevation_limit_deg": 0.7}
#: The paths a waypoint leg can follow: a constant heading, or the shortest way.
LEG_PATHS = ("rhumb", "great_circle")
#: The format 2 `defaults` and their values when a file leaves them out.
DEFAULTS = {"bank_angle_deg": 25.0, "max_climb_angle_deg": 15.0, "max_descent_angle_deg": 6.0,
            "path": LEG_PATHS[0], **LANDING_LIMITS}
#: Phases that take their heading from the format 2 start, not a key of their own.
_HEADING_FROM_START = ("ground_roll", "takeoff")

#: A landing's sections and keys, with the values used when a file leaves
#: them out; a key set to None has no default and must be given.
LANDING_SECTIONS = {
    "approach": {"final_length_nm": 5.0, "glide_path_deg": 3.0, "speed_kt": None,
                 "threshold_crossing_height_ft": 50.0},
    "touchdown": {"distance_m": 400.0, "speed_kt": None},
}
#: What a landing does after touching down; the first is the default.
AFTER_TOUCHDOWN = ("stop", "touch_and_go", "end")
#: A stopping landing's deceleration on the rollout when the file gives none [m/s²].
ROLLOUT_DECEL_MPS2 = 2.0
#: The sink rate a landing's flare ends on, at touchdown [ft/s].
TOUCHDOWN_SINK_FPS = 2.0
#: The hardest flare a landing may need: its pull-up, as a load factor above 1 g.
FLARE_MAX_G = 0.15
#: The site keys of a landing given by position rather than by runway.
SITE_KEYS = START_KEYS["on_ground"]

#: The mission formats `read_mission` reads; a file without `format` is format 1.
MISSION_FORMATS = (1, 2)


#: The frames a mission can be flown in; see `build_trajectory`.
NAV_FRAMES = ("ned", "wander")
#: Why a position at a pole is refused in NED, and what to do about it.
NEEDS_WANDER = ("is at a pole, where there is no North; fly the mission with "
                'nav_frame="wander"')


def check_nav_frame(nav_frame: str) -> None:
    """Refuses a frame that isn't one of `NAV_FRAMES`, with a ValueError."""
    if nav_frame not in NAV_FRAMES:
        raise ValueError(f"Unknown nav_frame: {nav_frame!r}")


class ConfigError(ValueError):
    """A mission or IMU-spec file that can't be used, and why.

    Attributes:
        file: The file's name.
        line: The 1-based line of the problem, or None when there is none.
        reason: The problem, in plain words.
    """

    def __init__(self, file: str, line: int | None, reason: str):
        self.file, self.line, self.reason = file, line, reason
        where = file if line is None else f"{file}, line {line}"
        super().__init__(f"{where}: {reason}")


class _Map(dict):
    """A parsed YAML mapping that remembers its line and each key's line."""

    line: int
    key_lines: dict
    source_name: str  # on the checked mission root


class _Seq(list):
    """A parsed YAML sequence that remembers its line and each item's line."""

    line: int
    item_lines: list


class _Loader(yaml.SafeLoader):
    """A safe loader that builds `_Map` and `_Seq` with their line numbers."""


def _construct_map(loader, node):
    loader.flatten_mapping(node)
    result = _Map()
    result.line = node.start_mark.line + 1
    result.key_lines = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=True)
        try:
            hash(key)
        except TypeError:                # as PyYAML's own constructor reports it
            raise yaml.constructor.ConstructorError(
                "while constructing a mapping", node.start_mark,
                "found unhashable key", key_node.start_mark) from None
        result[key] = loader.construct_object(value_node, deep=True)
        result.key_lines[key] = key_node.start_mark.line + 1
    return result


def _construct_seq(loader, node):
    result = _Seq(loader.construct_object(item, deep=True) for item in node.value)
    result.line = node.start_mark.line + 1
    result.item_lines = [item.start_mark.line + 1 for item in node.value]
    return result


_Loader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_map)
_Loader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_SEQUENCE_TAG, _construct_seq)


class _Checker:
    """Raises ConfigError for one file or text, named in each message as given."""

    def __init__(self, name: str, nav_frame: str = "ned"):
        check_nav_frame(nav_frame)
        self.name, self.nav_frame = name, nav_frame

    def fail(self, line, reason):
        raise ConfigError(self.name, line, reason)

    def load(self, path) -> _Map:
        """Reads a file and parses it with `parse`."""
        try:
            raw = Path(path).read_bytes()
        except OSError as exc:
            self.fail(None, f"the file can't be read ({exc.strerror or exc})")
        try:
            text = raw.decode("utf-8-sig")
        except UnicodeDecodeError:
            # Not UTF-8: for example a comment with a ° typed in a
            # Windows editor. Only comments, `name`, `description` and
            # phase labels can hold non-ASCII text, and none of them
            # steers the flight, so take the bytes as Latin-1, which
            # accepts any byte, as the loaders' old open() with the
            # system code page mostly did.
            text = raw.decode("latin-1")
        return self.parse(text)

    def parse(self, text: str) -> _Map:
        """Parses YAML text into a `_Map`, whose line numbers count from the text's first line."""
        try:
            data = yaml.load(text.removeprefix("\ufeff"), Loader=_Loader)
        except yaml.MarkedYAMLError as exc:
            mark = exc.problem_mark or exc.context_mark
            problem = exc.problem or exc.context or "not valid YAML"
            self.fail(mark.line + 1 if mark else None, f"YAML syntax error: {problem}")
        except yaml.YAMLError as exc:
            self.fail(None, f"YAML syntax error: {exc}")
        if data is None:
            self.fail(None, "the file is empty")
        if not isinstance(data, _Map):
            self.fail(None, "the top level must be a mapping of keys, such as `phases:`")
        return data

    def section(self, data: _Map, key: str, required: bool = True) -> _Map | None:
        """The mapping under a top-level key."""
        if key not in data:
            if required:
                self.fail(None, f"no `{key}:` section found{self._hint(data, key, ())}")
            return None
        value = data[key]
        if value is None:                # an empty section: no keys
            if not required:
                return None
            value = _Map()
            value.line, value.key_lines = data.key_lines[key], {}
        if not isinstance(value, _Map):
            self.fail(data.key_lines[key], f"`{key}:` must be a mapping of keys")
        return value

    def number(self, m: _Map, key: str, where: str, required: bool = True,
               known=(), minimum=None, above=None, below=None, nonzero=False, whole=False):
        """Checks one numeric value of a mapping."""
        if key not in m:
            if required:
                self.fail(m.line, f"{where} has no `{key}`{self._hint(m, key, known)}")
            return
        value = m[key]
        line = m.key_lines[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            self.fail(line, f"{where}: `{key}` must be a number, not {value!r}")
        if not math.isfinite(value):     # YAML's .nan and .inf
            self.fail(line, f"{where}: `{key}` must be a finite number, not {value!r}")
        if whole and value != int(value):
            self.fail(line, f"{where}: `{key}` must be a whole number, not {value!r}")
        if above is not None and value <= above:
            self.fail(line, f"{where}: `{key}` must be above {above}, not {value!r}")
        if below is not None and value >= below:
            self.fail(line, f"{where}: `{key}` must be below {below}, not {value!r}")
        if minimum is not None and value < minimum:
            self.fail(line, f"{where}: `{key}` must be {minimum} or more, not {value!r}")
        # Positions, wherever one is given. North has no direction at a
        # pole, so a truth flown in NED can't be there.
        if key == "lat_deg" and abs(value) > 90:
            self.fail(line, f"{where}: `lat_deg` must be between -90 and 90, not {value!r}")
        if key == "lat_deg" and abs(value) == 90 and self.nav_frame == "ned":
            self.fail(line, f"{where}: `lat_deg` {value!r} {NEEDS_WANDER}")
        if key == "lon_deg" and abs(value) > 180:
            self.fail(line, f"{where}: `lon_deg` must be between -180 and 180, not {value!r}")
        if nonzero and value == 0:
            self.fail(line, f"{where}: `{key}` must not be 0")

    def text(self, m: _Map, key: str, where: str) -> None:
        """Checks that an optional value of a mapping, when given, is text."""
        if key in m and not isinstance(m[key], str):
            self.fail(m.key_lines[key], f"{where}: `{key}` must be text, not {m[key]!r}")

    @staticmethod
    def _hint(m: _Map, key: str, known) -> str:
        """Names a key of the mapping that looks like a misspelling of ``key``."""
        others = [k for k in m if isinstance(k, str) and k not in known]
        close = difflib.get_close_matches(key, others, n=1, cutoff=0.75)
        return f" (is `{close[0]}` a misspelling of it?)" if close else ""


def read_mission(path: str | Path, need_dt: bool = False, nav_frame: str = "ned") -> dict:
    """Reads and checks a mission YAML file.

    `read_mission_text` does the same for YAML text, such as a mission the
    planner hasn't saved.

    Args:
        path: The mission file.
        need_dt: True when the caller gives no time step, so the file's
            ``simulation_time.dt_s`` is required.
        nav_frame: The frame the mission will be flown in, "ned" or "wander";
            only "wander" can have a position at a pole. Defaults to "ned".

    Returns:
        dict: The parsed mission, in format 2. A format 1 file is converted:
            its `departure` becomes an on-ground `start` with the ground
            roll's heading, and `nav_bank_angle_deg` becomes
            `defaults.bank_angle_deg`. `defaults` holds every default, given
            or not.

    Raises:
        ConfigError: If the file can't be read or breaks a rule of the
            mission reference.
    """
    check = _Checker(Path(path).name, nav_frame)
    return _check_mission(check, check.load(path), need_dt)


def read_mission_text(text: str, name: str = "mission.yaml", need_dt: bool = False,
                      nav_frame: str = "ned") -> dict:
    """Reads and checks a mission given as YAML text, as `read_mission` reads a file.

    Args:
        text: The mission, as the text of a YAML file.
        name: The name errors give for the text, exactly as given, where
            `read_mission` gives the file's name. Defaults to
            "mission.yaml".
        need_dt: True when the caller gives no time step, so the text's
            ``simulation_time.dt_s`` is required.
        nav_frame: The frame the mission will be flown in, "ned" or "wander";
            only "wander" can have a position at a pole. Defaults to "ned".

    Returns:
        dict: The parsed mission, in format 2, exactly as `read_mission`
            returns it for a file holding the same text.

    Raises:
        ConfigError: If the text breaks a rule of the mission reference.
            Its line numbers count from the text's first line.

    Examples:
        A draft whose climb lacks its target altitude, on line 6 of the text:

        >>> from ins_sim.config.checks import read_mission_text
        >>> draft = '''format: 2
        ... start:
        ...   airborne: {lat_deg: 18.5, lon_deg: -67.0, alt_ft: 5000, heading_deg: 90, speed_kt: 250}
        ... simulation_time: {}
        ... phases:
        ...   - {type: climb, pitch_deg: 5, speed_kt: 250}
        ... '''
        >>> read_mission_text(draft, name="draft.yaml")
        Traceback (most recent call last):
        ...
        ins_sim.config.checks.ConfigError: draft.yaml, line 6: phase 1 (climb) has no `to_altitude_ft`
        >>> fixed = draft.replace("pitch_deg: 5", "pitch_deg: 5, to_altitude_ft: 8000")
        >>> read_mission_text(fixed)["phases"][0]["to_altitude_ft"]
        8000
    """
    check = _Checker(name, nav_frame)
    return _check_mission(check, check.parse(text), need_dt)


def _check_mission(check: _Checker, data: _Map, need_dt: bool) -> dict:
    """Checks a parsed mission and returns it in format 2; see `read_mission`."""
    if "phases" not in data:
        check.fail(None, "no `phases:` list found")

    fmt = data.get("format", 1)
    if isinstance(fmt, bool) or not isinstance(fmt, int) or fmt not in MISSION_FORMATS:
        check.fail(data.key_lines["format"],
                   f"`format` must be 1 or 2, not {fmt!r}")
    check.text(data, "description", "the mission")

    if fmt == 1:
        if "start" in data:
            check.fail(data.key_lines["start"], "`start:` needs `format: 2`; a format 1 "
                                                "mission starts at `departure:`")
        if "defaults" in data:
            check.fail(data.key_lines["defaults"], "`defaults:` needs `format: 2`; a format 1 "
                                                   "mission sets its bank angle in `departure:`")
        dep = check.section(data, "departure")
        for key in ("lat_deg", "lon_deg", "alt_ft"):
            check.number(dep, key, "`departure`", known=("nav_bank_angle_deg",))
        check.number(dep, "nav_bank_angle_deg", "`departure`", required=False,
                     above=0, below=90)          # as defaults.bank_angle_deg, which it becomes
        start_kind = "on_ground"
    else:
        start_kind = _check_start(check, data)
        defaults = check.section(data, "defaults", required=False) or {}
        for key in DEFAULTS:
            if key != "path":
                check.number(defaults, key, "`defaults`", required=False, known=DEFAULTS,
                             above=0, below=90 if key.endswith("_deg") else None)
        _check_path(check, defaults, "`defaults`")

    sim = check.section(data, "simulation_time")
    if need_dt:                          # otherwise dt_s is never read
        check.number(sim, "dt_s", "`simulation_time`", above=0)

    phases = data["phases"]
    if not isinstance(phases, _Seq):
        check.fail(data.key_lines["phases"], "`phases:` must be a list of phases")
    if not phases:
        check.fail(data.key_lines["phases"], "`phases:` lists no phases")

    altitude_set = start_kind == "airborne"      # an airborne start gives `alt_ft`
    for i, (phase, line) in enumerate(zip(phases, phases.item_lines), start=1):
        if not isinstance(phase, _Map):
            check.fail(line, f"phase {i} must be a mapping with a `type` key")
        if "type" not in phase:
            check.fail(line, f"phase {i} has no `type`")
        ptype = phase["type"]
        type_line = phase.key_lines["type"]
        if not isinstance(ptype, str) or ptype not in PHASE_KEYS:
            check.fail(type_line, f"phase {i} has an unknown type {ptype!r}; the types "
                                  "are ground_roll, takeoff, climb, waypoint, speed_ramp "
                                  "and landing")
        check.text(phase, "label", f"phase {i} ({ptype})")
        where = _phase_name(i, phase)
        if i == 1 and ptype != "ground_roll" and start_kind == "on_ground":
            check.fail(type_line, "the first phase must be a 'ground_roll': a mission "
                                  "starts from rest at the departure point")
        if ptype == "landing" and fmt == 1:
            check.fail(type_line, f"{where}: a 'landing' needs `format: 2`")
        # What the phase before this one left the aircraft doing: a landing
        # that stops leaves it at rest, one that touches and goes rolling.
        before = phases[i - 2] if i > 1 else None
        after = (before.get("after_touchdown", AFTER_TOUCHDOWN[0])
                 if isinstance(before, _Map) and before.get("type") == "landing" else None)
        if ptype == "ground_roll" and i > 1 and after != "stop":
            check.fail(type_line, f"{where}: a 'ground_roll' must be the first phase, or "
                                  "come straight after a 'landing' with "
                                  "`after_touchdown: stop`")
        if ptype == "ground_roll" and i == 1 and start_kind == "airborne":
            check.fail(type_line, f"{where}: a mission with an airborne start can't "
                                  "begin with a 'ground_roll'; start it `on_ground` instead")
        if ptype == "takeoff" and (before is None or before.get("type") != "ground_roll") \
                and after != "touch_and_go":
            check.fail(type_line, f"{where}: a 'takeoff' must come straight after a "
                                  "'ground_roll', or a 'landing' with "
                                  "`after_touchdown: touch_and_go`")

        optional = {"waypoint": ("speed_kt", *(("loiter",) if fmt == 1 else ("path", "pattern"))),
                    "speed_ramp": ("speed_end_kt", "speed_end_mach")}.get(ptype, ())
        required = PHASE_KEYS[ptype]
        if fmt == 2 and ptype in _HEADING_FROM_START:
            if "heading_deg" in phase:
                check.fail(phase.key_lines["heading_deg"],
                           f"{where}: format 2 takes the heading from `start`, so "
                           "remove `heading_deg` here")
            required = tuple(k for k in required if k != "heading_deg")
        known = required + optional
        for key in required:
            check.number(phase, key, where, known=known,
                         above=0 if key in _PHASE_ABOVE_ZERO else None,
                         nonzero=(ptype == "climb" and key == "pitch_deg"))

        if ptype == "waypoint":
            check.number(phase, "speed_kt", where, required=False, above=0)
            if fmt == 1:
                if "path" in phase:
                    check.fail(phase.key_lines["path"],
                               f"{where}: `path` needs `format: 2`; the legs of a format 1 "
                               "mission are rhumb lines")
                if "pattern" in phase:
                    check.fail(phase.key_lines["pattern"],
                               f"{where}: `pattern` needs `format: 2`; a format 1 "
                               "mission circles with `loiter`")
                if phase.get("loiter") is not None:     # empty: no loiter
                    _check_loiter(check, phase, where)
            else:
                if "loiter" in phase:
                    check.fail(phase.key_lines["loiter"],
                               f"{where}: format 2 circles with `pattern: {{type: orbit, "
                               "turns: ...}` in place of `loiter`")
                _check_path(check, phase, where)
                if phase.get("pattern") is not None:    # empty: no pattern
                    _check_pattern(check, phase, where)
        elif ptype == "landing":
            _check_landing(check, phase, where, {**DEFAULTS, **defaults},
                           phases[i] if i < len(phases) else None)
        elif ptype == "speed_ramp":
            if "speed_end_mach" in phase:
                check.number(phase, "speed_end_mach", where, above=0)
                if not altitude_set:
                    check.fail(phase.key_lines["speed_end_mach"],
                               f"{where}: speed_end_mach needs an earlier 'climb' or "
                               "'waypoint' phase to set the altitude that fixes the "
                               "speed of sound")
            elif "speed_end_kt" in phase:
                check.number(phase, "speed_end_kt", where, above=0)
            else:
                check.fail(phase.line, f"{where} has neither `speed_end_kt` nor "
                                       f"`speed_end_mach`{check._hint(phase, 'speed_end_kt', known)}")
        if fmt == 1 and ptype == "takeoff" and phase["heading_deg"] != phases[0]["heading_deg"]:
            check.fail(phase.key_lines["heading_deg"],
                       f"{where}: `heading_deg` {phase['heading_deg']!r} differs from the "
                       f"ground roll's {phases[0]['heading_deg']!r}; a takeoff holds the "
                       "runway heading, so give both the same")
        altitude_set = altitude_set or ptype in ("climb", "waypoint")

    if fmt == 1:
        _convert_format_1(data)
    data["defaults"] = {**DEFAULTS, **(data.get("defaults") or {})}
    _check_flight(check, data)
    data.source_name = check.name  # Geometry errors are found when flying the mission.
    return data


def _convert_format_1(data: _Map) -> None:
    """Turns a checked format 1 mission into format 2, in place."""
    dep = data.pop("departure")
    phases = data["phases"]
    data["format"] = 2
    data["start"] = {"on_ground": {
        "lat_deg": dep["lat_deg"], "lon_deg": dep["lon_deg"],
        "elevation_ft": dep["alt_ft"], "heading_deg": phases[0]["heading_deg"]}}
    if "nav_bank_angle_deg" in dep:
        data["defaults"] = {"bank_angle_deg": dep["nav_bank_angle_deg"]}
    for phase in phases:
        if phase["type"] in _HEADING_FROM_START:
            del phase["heading_deg"]
        if phase["type"] == "waypoint" and "loiter" in phase:
            loiter = phase.pop("loiter")
            if loiter is not None:          # an empty loiter: no circles
                phase["pattern"] = {"type": "orbit", "turns": loiter["n_turns"],
                                    **({"direction": loiter["direction"]}
                                       if "direction" in loiter else {}),
                                    "bank_angle_deg": loiter["bank_angle_deg"]}


def _check_start(check: _Checker, data: _Map) -> str:
    """Checks a format 2 `start` and returns its kind, on_ground or airborne."""
    if "departure" in data:
        check.fail(data.key_lines["departure"],
                   "format 2 starts at `start:`, not `departure:`: give "
                   "`start: {on_ground: {lat_deg, lon_deg, elevation_ft, heading_deg}}`")
    start = check.section(data, "start")
    kinds = [k for k in START_KEYS if k in start]
    if len(kinds) != 1:
        found = " and ".join(f"`{k}`" for k in kinds) or "neither"
        # A misspelling can only explain a missing kind, not two of them.
        hints = [] if kinds else [check._hint(start, k, START_KEYS) for k in START_KEYS]
        hint = next((h for h in hints if h), "")
        check.fail(data.key_lines["start"], "`start:` must hold one of `on_ground` or "
                                            f"`airborne`, not {found}{hint}")
    kind = kinds[0]
    where = f"`start`, `{kind}`"
    value = start[kind]
    if not isinstance(value, _Map):
        check.fail(start.key_lines[kind], f"{where} must be a mapping of keys")
    value.line = start.key_lines[kind]      # a missing key is reported at `on_ground:`
    if kind == "on_ground" and "runway" in value:
        given = [k for k in START_KEYS[kind] if k in value]
        if given:
            check.fail(value.key_lines[given[0]],
                       f"{where}: give either a `runway` or `{given[0]}` and the other site "
                       "keys, not both")
        value.update(_resolve_runway(check, value, "runway", where))
        return kind
    if kind == "on_ground" and not any(k in value for k in START_KEYS[kind]):
        hint = check._hint(value, "runway", START_KEYS[kind])
        check.fail(value.line, f"{where} needs a `runway`, or `lat_deg`, `lon_deg`, "
                               f"`elevation_ft` and `heading_deg`{hint}")
    for key in START_KEYS[kind]:
        check.number(value, key, where, known=START_KEYS[kind],
                     above=0 if key == "speed_kt" else None)
    return kind


#: The keys of a runway reference; `elevation_ft` only where the table has none.
RUNWAY_KEYS = ("airport", "runway", "elevation_ft")


def _resolve_runway(check: _Checker, m: _Map, key: str, where: str) -> dict:
    """Looks up the runway reference ``m[key]`` in the runway table.

    Returns:
        dict: The runway end's ``lat_deg``, ``lon_deg``, ``elevation_ft``
            and ``heading_deg``, as a site gives them, and its
            ``length_ft``, None where the table has none.
    """
    from ins_sim.config.runways import RunwayNotFoundError

    ref = m[key]
    where = f"{where}, `{key}`"
    if not isinstance(ref, _Map):
        check.fail(m.key_lines[key], f"{where} must be a mapping such as "
                                     '`{airport: TJBQ, runway: "08"}`')
    ref.line = m.key_lines[key]
    idents = {}
    for k in ("airport", "runway"):
        if k not in ref:
            check.fail(ref.line, f"{where} has no `{k}`{check._hint(ref, k, RUNWAY_KEYS)}")
        value = ref[k]
        # YAML reads `runway: 26` as a number; a whole number is an ident too.
        if isinstance(value, bool) or not isinstance(value, (str, int)) or not str(value).strip():
            example = "TJBQ" if k == "airport" else '"08"'
            check.fail(ref.key_lines[k], f"{where}: `{k}` must be an ident such as "
                                         f"{example}, not {value!r}")
        idents[k] = str(value)
    end = _find_runway_or_padded(idents["airport"], idents["runway"], ref["runway"])
    if isinstance(end, RunwayNotFoundError):
        bad = "airport" if str(end).startswith("no airport") else "runway"
        check.fail(ref.key_lines[bad], f"{where}: {end}")
    if isinstance(ref["runway"], int):
        # Keep the table's ident, so an unquoted 07 is written back as "07".
        ref["runway"] = end.runway
    elevation_ft = end.elevation_ft
    if "elevation_ft" in ref:
        if elevation_ft is not None:
            check.fail(ref.key_lines["elevation_ft"],
                       f"{where}: the runway table gives {end.airport} {end.runway} an "
                       f"elevation of {elevation_ft:g} ft, so remove `elevation_ft` here")
        check.number(ref, "elevation_ft", where)
        elevation_ft = ref["elevation_ft"]
    elif elevation_ft is None:
        check.fail(ref.line, f"{where}: the runway table has no elevation for "
                             f"{end.airport} {end.runway}, so give `elevation_ft`")
    return {"lat_deg": end.lat_deg, "lon_deg": end.lon_deg,
            "elevation_ft": elevation_ft, "heading_deg": end.heading_deg,
            "length_ft": end.length_ft}


def _find_runway_or_padded(airport: str, runway: str, raw):
    """Looks up a runway end, or returns the RunwayNotFoundError.

    YAML reads an unquoted `07` as the number 7 (octal), and YAML 1.2
    readers read `08` as 8, so a single-digit number may have lost its
    leading 0: if it isn't found as written, its two-digit ident is tried.
    If that fails too, the error for the ident as written is returned.
    """
    from ins_sim.config.runways import RunwayNotFoundError, find_runway

    try:
        return find_runway(airport, runway)
    except RunwayNotFoundError as exc:
        if isinstance(raw, bool) or not isinstance(raw, int) or not 0 <= raw <= 9:
            return exc
        try:
            return find_runway(airport, f"{raw:02d}")
        except RunwayNotFoundError:
            return exc


#: The pattern types and their own keys, after the common `type` and
#: `bank_angle_deg`.
PATTERN_KEYS = {"orbit": ("turns", "direction"),
                "racetrack": ("inbound_course_deg", "leg_time_min", "leg_length_nm", "turns", "laps"),
                "figure_eight": ("axis_deg", "loops", "first_turn"),
                "raster": ("track_deg", "line_length_nm", "line_spacing_m", "lines", "first_turn")}


def _submap(check: _Checker, m: _Map, key: str, where: str) -> _Map:
    """The mapping under a phase's key, remembering where it is; an empty one has no keys."""
    value = m[key]
    if value is None:
        value = _Map()
        value.key_lines = {}
    elif not isinstance(value, _Map):
        check.fail(m.key_lines[key], f"{where}: `{key}` must be a mapping of keys")
    value.line = m.key_lines[key]
    return value


def landing_limits(phase: dict, defaults: dict) -> dict:
    """The gate and limits a landing is judged by.

    Args:
        phase: The landing.
        defaults: The mission's `defaults`, every one filled in.

    Returns:
        dict: The values of `LANDING_LIMITS`: the landing's own from its
            `assess`, and the mission's for the rest.
    """
    return {**{key: defaults[key] for key in LANDING_LIMITS}, **(phase.get("assess") or {})}


def _check_landing(check: _Checker, phase: _Map, where: str, defaults: dict,
                   following) -> None:
    """Checks a `landing` phase and its place in the mission.

    A runway is looked up in the runway table, and its threshold's
    position, elevation and heading are put in the phase as `site`, so
    the builder reads one either way.

    Args:
        check: The checker.
        phase: The landing.
        where: The phase, for messages.
        defaults: The mission's `defaults`, every one filled in.
        following: The next phase, or None when the landing is last.
    """
    known = ("runway", "site", "approach", "touchdown", "after_touchdown",
             "rollout_decel_mps2", "assess")
    given = [k for k in ("runway", "site") if k in phase]
    if len(given) != 1:
        if given:
            check.fail(phase.key_lines["site"],
                       f"{where}: give a `runway` or a `site`, not both")
        hint = check._hint(phase, "runway", known) or check._hint(phase, "site", known)
        check.fail(phase.line, f"{where} needs a `runway` or a `site`{hint}")
    if "runway" in phase:
        phase["site"] = _resolve_runway(check, phase, "runway", where)
    else:
        site = _submap(check, phase, "site", where)
        for key in SITE_KEYS:
            check.number(site, key, f"{where}, `site`", known=SITE_KEYS)

    sections = {}
    for name, keys in LANDING_SECTIONS.items():
        if name not in phase:
            if None in keys.values():               # it has a key to give
                need = next(k for k, v in keys.items() if v is None)
                check.fail(phase.line, f"{where} has no `{name}`; it needs at least "
                                       f"`{need}`{check._hint(phase, name, known)}")
            sections[name] = dict(keys)
            continue
        sub = _submap(check, phase, name, where)
        for key, default in keys.items():
            check.number(sub, key, f"{where}, `{name}`", required=default is None,
                         known=tuple(keys),
                         **({"minimum": 0} if key in ("threshold_crossing_height_ft",
                                                      "distance_m") else
                            {"above": 0, **({"below": 90} if key.endswith("_deg") else {})}))
        sections[name] = {**keys, **sub}
    approach, touchdown = sections["approach"], sections["touchdown"]
    own = _submap(check, phase, "assess", where) if "assess" in phase else {}
    for key in LANDING_LIMITS:
        check.number(own, key, f"{where}, `assess`", required=False, above=0,
                     below=90 if key.endswith("_deg") else None)

    glide_deg = float(approach["glide_path_deg"])
    limit = defaults["max_descent_angle_deg"]
    if glide_deg > limit:
        check.fail(_line(phase, "approach", "glide_path_deg"),
                   f"{where}, `approach`: a `glide_path_deg` of {glide_deg:g}° is steeper "
                   f"than `defaults.max_descent_angle_deg` ({limit:g}°)")
    if float(touchdown["speed_kt"]) > float(approach["speed_kt"]):
        check.fail(_line(phase, "touchdown", "speed_kt"),
                   f"{where}, `touchdown`: a `speed_kt` of {touchdown['speed_kt']:g} is "
                   f"faster than the approach's {approach['speed_kt']:g}; the flare "
                   "slows down")
    tch_ft = float(approach["threshold_crossing_height_ft"])
    dh_ft = float(landing_limits(phase, defaults)["decision_height_ft"])
    dh_from, dh_line = (("assess", own.key_lines["decision_height_ft"])
                        if "decision_height_ft" in own else ("defaults", phase.line))
    if dh_ft <= tch_ft:
        check.fail(dh_line,
                   f"{where}, `{dh_from}`: the `decision_height_ft` of {dh_ft:g} ft must be "
                   f"above the threshold crossing height, {tch_ft:g} ft, for the gate to "
                   "be on the final")
    gate_nm = (dh_ft - tch_ft) * 0.3048 / math.tan(math.radians(glide_deg)) / 1852.0
    final_nm = float(approach["final_length_nm"])
    if gate_nm > final_nm:
        check.fail(dh_line,
                   f"{where}, `{dh_from}`: at a `decision_height_ft` of {dh_ft:g} ft the gate "
                   f"is {gate_nm:.2f} NM from the threshold, beyond the final of "
                   f"{final_nm:g} NM")

    _check_flare(check, phase, where, approach, touchdown)

    after = phase.get("after_touchdown", AFTER_TOUCHDOWN[0])
    after_line = phase.key_lines.get("after_touchdown", phase.key_lines["type"])
    if after not in AFTER_TOUCHDOWN:
        check.fail(after_line, f"{where}: `after_touchdown` must be stop, touch_and_go "
                               f"or end, not {after!r}")
    if "rollout_decel_mps2" in phase:
        if after != "stop":
            check.fail(phase.key_lines["rollout_decel_mps2"],
                       f"{where}: `rollout_decel_mps2` is used only by "
                       f"`after_touchdown: stop`, not {after}")
        check.number(phase, "rollout_decel_mps2", where, above=0)
    # A next phase whose type isn't known is left to its own check, which
    # reports it on its line.
    nxt = following.get("type") if isinstance(following, _Map) else None
    known_next = isinstance(nxt, str) and nxt in PHASE_KEYS
    if after == "touch_and_go" and (following is None or (known_next and nxt != "takeoff")):
        check.fail(after_line, f"{where}: after a touch and go the next phase must be a "
                               "'takeoff'" + ("" if following is None else f", not a {nxt!r}"))
    if after == "end" and following is not None:
        check.fail(after_line, f"{where}: a landing with `after_touchdown: end` must be "
                               "the last phase")
    if after == "stop" and known_next and nxt != "ground_roll":
        check.fail(after_line, f"{where}: after a landing that stops, only a "
                               f"'ground_roll' can follow, not a {nxt!r}")


def _check_flare(check: _Checker, phase: _Map, where: str, approach: dict,
                 touchdown: dict) -> None:
    """Checks that a landing's flare fits: not too hard, and starting past the threshold."""
    shape = flare_shape(approach, touchdown)
    distance_m = float(touchdown["distance_m"])
    line = _line(phase, "touchdown", "distance_m")
    fits = shape["fits_m"]
    if fits is not None:                # rounded inward, so both ends pass
        low, high = math.ceil(fits[0]), math.floor(fits[1])
        hint = (f"; touch down {low} to {high} m past the threshold" if low <= high else
                f"; touch down {fits[0]:.1f} to {fits[1]:.1f} m past the threshold")
    else:
        hint = ""
    if shape["slope_end"] >= math.tan(math.radians(float(approach["glide_path_deg"]))):
        check.fail(_line(phase, "touchdown", "speed_kt"),
                   f"{where}, `touchdown`: at a `speed_kt` of {touchdown['speed_kt']:g}, a "
                   f"touchdown sinking at {TOUCHDOWN_SINK_FPS:g} ft/s is as steep as the glide "
                   "path, so there is no flare to fly")
    if fits is None:
        check.fail(line, f"{where}, `touchdown`: no flare fits this approach: from the glide "
                         "path it would have to start before the threshold or pull more than "
                         f"{FLARE_MAX_G:g} g; raise the `threshold_crossing_height_ft`, or "
                         "slow the approach")
    elif shape["pull_g"] > FLARE_MAX_G:
        pull = (f"the flare can't reach it from the glide path, which meets the runway "
                f"{shape['meets_m']:.0f} m past the threshold" if math.isinf(shape["pull_g"])
                else f"the flare would pull {shape['pull_g']:.2f} g, more than "
                     f"{FLARE_MAX_G:g} g")
        check.fail(line, f"{where}, `touchdown`: at a `distance_m` of {distance_m:g} "
                         f"{pull}{hint}")
    elif shape["start_m"] < 0.0:
        check.fail(line, f"{where}, `touchdown`: at a `distance_m` of {distance_m:g} the "
                         f"flare would start {-shape['start_m']:.0f} m before the "
                         f"threshold{hint}")


def flare_shape(approach: dict, touchdown: dict) -> dict:
    """The flare a landing flies, from its `approach` and `touchdown`.

    The glide path meets the runway `threshold_crossing_height_ft` ÷
    tan(`glide_path_deg`) past the threshold. The flare leaves it on a
    curve whose slope changes steadily with the distance flown, from the
    glide path's to that of sinking at `TOUCHDOWN_SINK_FPS` at the
    touchdown speed, and touches down `distance_m` past the threshold. A
    flare that blends out of the glide path always lands beyond where the
    glide path meets the runway, and the closer to it, the harder it
    pulls.

    Args:
        approach: The landing's `approach`, every key filled in.
        touchdown: Its `touchdown`, every key filled in.

    Returns:
        dict: `meets_m` (where the glide path meets the runway, past the
        threshold), `start_m` (where the flare starts, past it),
        `length_m` (its length along the runway), `height_m` (its height
        at the start, above the runway), `slope_end` (tan of the path
        angle at touchdown), `pull_g` (its pull-up at the approach speed,
        as a load factor above 1 g; inf when it can't land there), and
        the touchdown distances that fit the limits, `fits_m` (lowest,
        highest), or None when none fit.
    """
    ft, kt = 0.3048, 0.514444
    slope = math.tan(math.radians(float(approach["glide_path_deg"])))
    sink = TOUCHDOWN_SINK_FPS * ft
    v_td = float(touchdown["speed_kt"]) * kt
    slope_end = sink / math.sqrt(max(v_td * v_td - sink * sink, 1e-12))
    meets_m = float(approach["threshold_crossing_height_ft"]) * ft / slope
    v_app = float(approach["speed_kt"]) * kt
    distance_m = float(touchdown["distance_m"])
    shape = {"slope_end": slope_end, "meets_m": meets_m, "fits_m": None}
    if slope_end >= slope:              # it sinks as fast as the glide path at touchdown
        return {**shape, "start_m": distance_m, "length_m": 0.0, "height_m": 0.0,
                "pull_g": math.inf}
    # The flare's drop is its length times the mean of its end slopes.
    k = 2.0 * slope / (slope - slope_end)
    length_m = max(k * (distance_m - meets_m), 0.0)
    pull_g = ((slope - slope_end) * v_app * v_app / (9.80665 * length_m)
              if length_m > 0.0 else math.inf)
    lowest = meets_m + (slope - slope_end) * v_app * v_app / (9.80665 * FLARE_MAX_G) / k
    highest = k * meets_m / (k - 1.0)   # where it would start on the threshold
    return {**shape, "start_m": distance_m - length_m, "length_m": length_m,
            "height_m": 0.5 * (slope + slope_end) * length_m, "pull_g": pull_g,
            "fits_m": (lowest, highest) if lowest <= highest else None}


def _line(phase: _Map, section: str, key: str) -> int:
    """The line of a landing section's key, or of the section, or of the phase."""
    sub = phase.get(section)
    if isinstance(sub, _Map):
        return sub.key_lines.get(key, sub.line)
    return phase.key_lines.get(section, phase.line)


def _check_path(check: _Checker, data: _Map, where: str) -> None:
    """Checks the `path` of a waypoint's leg, or of `defaults`."""
    if "path" in data and data["path"] not in LEG_PATHS:
        check.fail(data.key_lines["path"],
                   f"{where}: `path` must be {' or '.join(LEG_PATHS)}, not {data['path']!r}")


def _check_pattern(check: _Checker, phase: _Map, where: str) -> None:
    """Checks a format 2 waypoint's `pattern`."""
    pattern = phase["pattern"]
    if not isinstance(pattern, _Map):
        check.fail(phase.key_lines["pattern"], f"{where}: `pattern` must be a mapping of keys")
    pattern.line = phase.key_lines["pattern"]
    where = f"{where}, `pattern`"
    *others, last = PATTERN_KEYS
    types = f"{', '.join(others)} and {last}"
    if "type" not in pattern:
        check.fail(pattern.line, f"{where} has no `type`; the types are {types}")
    ptype = pattern["type"]
    if not isinstance(ptype, str) or ptype not in PATTERN_KEYS:
        check.fail(pattern.key_lines["type"],
                   f"{where} has an unknown type {ptype!r}; the types are {types}")
    where = f"{where} ({ptype})"
    if pattern.get("exit") is not None:            # empty: no change
        _check_exit(check, pattern, where)
    known = ("type", "bank_angle_deg", "exit") + PATTERN_KEYS[ptype]
    check.number(pattern, "bank_angle_deg", where, required=False, above=0, below=90)
    if ptype == "orbit":
        check.number(pattern, "turns", where, known=known, above=0, whole=True)
        side_key = "direction"
    elif ptype == "figure_eight":
        check.number(pattern, "loops", where, known=known, above=0, whole=True)
        check.number(pattern, "axis_deg", where, required=False)
        side_key = "first_turn"
    elif ptype == "raster":
        check.number(pattern, "lines", where, known=known, above=0, whole=True)
        check.number(pattern, "line_length_nm", where, known=known, above=0)
        check.number(pattern, "line_spacing_m", where, known=known, above=0)
        check.number(pattern, "track_deg", where, required=False)
        side_key = "first_turn"
    else:
        check.number(pattern, "laps", where, known=known, above=0, whole=True)
        check.number(pattern, "inbound_course_deg", where, required=False)
        if "leg_time_min" in pattern and "leg_length_nm" in pattern:
            check.fail(pattern.key_lines["leg_length_nm"],
                       f"{where}: give `leg_time_min` or `leg_length_nm`, not both")
        check.number(pattern, "leg_time_min", where, required=False, above=0)
        check.number(pattern, "leg_length_nm", where, required=False, above=0)
        side_key = "turns"
    side = pattern.get(side_key, "right")
    if side not in ("right", "left"):
        check.fail(pattern.key_lines[side_key],
                   f"{where}: `{side_key}` must be right or left, not {side!r}")


EXIT_CHANGES = ("spread", "last_leg")


def _check_exit(check: _Checker, pattern: _Map, where: str) -> None:
    """Checks a pattern's `exit`: the altitude and speed it ends on."""
    exit_ = pattern["exit"]
    if not isinstance(exit_, _Map):
        check.fail(pattern.key_lines["exit"], f"{where}: `exit` must be a mapping of keys")
    exit_.line = pattern.key_lines["exit"]
    where = f"{where}, `exit`"
    if "alt_ft" not in exit_ and "speed_kt" not in exit_:
        known = ("alt_ft", "speed_kt", "change")
        hint = check._hint(exit_, "alt_ft", known) or check._hint(exit_, "speed_kt", known)
        check.fail(exit_.line, f"{where} needs `alt_ft` or `speed_kt`{hint}")
    check.number(exit_, "alt_ft", where, required=False)
    check.number(exit_, "speed_kt", where, required=False, above=0)
    change = exit_.get("change", "spread")
    if change not in EXIT_CHANGES:
        check.fail(exit_.key_lines["change"],
                   f"{where}: `change` must be spread or last_leg, not {change!r}")


#: The shortest time a racetrack leg or a raster line may take [s]. The
#: truth's velocity is smoothed over about 2 s either side of a change
#: (`build_trajectory`), so a leg needs a few of those to roll level
#: between its turns; shorter, the turns run into each other.
MIN_LEG_S = 10.0


def _phase_name(i: int, phase: dict) -> str:
    """Names phase i in a message by its type and, if it has one, its label.

    The label is put on one line, so a folded or multi-line one keeps the
    message whole; a blank label names nothing.
    """
    label = " ".join(phase.get("label", "").split())
    return f'phase {i} ({phase["type"]} "{label}")' if label else f"phase {i} ({phase['type']})"


def _check_flight(check: _Checker, data: dict) -> None:
    """Checks what depends on the speed and altitude reached: Mach numbers and patterns.

    The speed and altitude are followed through the phases, as the
    builder flies them. A Mach number needs an altitude of at most
    `ISA_TOP`, as the standard atmosphere is modelled no higher. A
    racetrack's legs and a raster's lines must take at least `MIN_LEG_S`
    at the faster of the pattern's two speeds.
    A climb or descent must be no steeper than the `defaults` limits,
    over the pattern's nominal length, at the
    radius of the faster of its two speeds: an orbit's circles, a
    racetrack's laps of two half circles and two legs, a figure-eight's
    loops of two circles, or a raster's lines, without the turns between
    them, without a join; or, for `change: last_leg`, one circle or one
    leg or line.
    """
    defaults = data["defaults"]
    kind, start = next(iter(data["start"].items()))
    speed_kt = float(start.get("speed_kt", 0.0))
    alt_ft = float(start["alt_ft" if kind == "airborne" else "elevation_ft"])
    for i, phase in enumerate(data["phases"], start=1):
        ptype = phase["type"]
        if ptype in ("ground_roll", "takeoff", "climb"):
            speed_kt = float(phase["speed_final_kt" if ptype == "ground_roll" else "speed_kt"])
            alt_ft = float(phase.get("to_altitude_ft", alt_ft))
        elif ptype == "landing":
            speed_kt = float(phase["touchdown"]["speed_kt"])
            alt_ft = float(phase["site"]["elevation_ft"])
        elif ptype == "speed_ramp":
            if "speed_end_mach" not in phase:
                speed_kt = float(phase["speed_end_kt"])
            elif alt_ft * 0.3048 > ISA_TOP:
                check.fail(phase.key_lines["speed_end_mach"],
                           f"{_phase_name(i, phase)}: `speed_end_mach` can't be converted to a "
                           f"speed at {alt_ft:,.0f} ft, as the standard atmosphere is modelled "
                           f"only up to {math.floor(ISA_TOP / 0.3048):,} ft; give "
                           "`speed_end_kt` instead")
            else:
                speed_kt = mach_to_speed(float(phase["speed_end_mach"]), alt_ft * 0.3048) / 0.514444
        if ptype != "waypoint":
            continue
        speed_kt = float(phase.get("speed_kt", speed_kt))
        alt_ft = float(phase["alt_ft"])
        pattern = phase.get("pattern")
        if pattern is None:
            continue
        exit_ = pattern.get("exit") or {}
        exit_speed_kt = float(exit_.get("speed_kt", speed_kt))
        where = f"{_phase_name(i, phase)}, `pattern` ({pattern['type']})"
        _check_leg_time(check, pattern, where, speed_kt, max(speed_kt, exit_speed_kt))
        climb_ft = float(exit_.get("alt_ft", alt_ft)) - alt_ft
        if climb_ft:
            v = max(speed_kt, exit_speed_kt) * 0.514444
            bank = float(pattern.get("bank_angle_deg", defaults["bank_angle_deg"]))
            circle_m = 2.0 * math.pi * v * v / (9.80665 * math.tan(math.radians(bank)))
            last_leg = exit_.get("change", "spread") == "last_leg"
            if pattern["type"] == "orbit":
                length_m = circle_m * (1 if last_leg else int(pattern["turns"]))
                over = "its last circle" if last_leg else "its circles"
            elif pattern["type"] == "figure_eight":
                length_m = circle_m * (1 if last_leg else 2 * int(pattern["loops"]))
                over = "its last circle" if last_leg else "its loops"
            elif pattern["type"] == "raster":
                line_m = float(pattern["line_length_nm"]) * 1852.0
                length_m = line_m * (1 if last_leg else int(pattern["lines"]))
                over = "its last line" if last_leg else "its lines"
            else:
                leg_m = (float(pattern["leg_length_nm"]) * 1852.0 if "leg_length_nm" in pattern
                         else float(pattern.get("leg_time_min", 1.0)) * 60.0 * speed_kt * 0.514444)
                length_m = leg_m if last_leg else int(pattern["laps"]) * (circle_m + 2.0 * leg_m)
                over = "its last leg" if last_leg else "its laps"
            angle = math.degrees(math.atan2(abs(climb_ft) * 0.3048, length_m))
            limit_key = "max_climb_angle_deg" if climb_ft > 0 else "max_descent_angle_deg"
            if angle > defaults[limit_key]:
                way = "climb" if climb_ft > 0 else "descent"
                check.fail(exit_.key_lines["alt_ft"],
                           f"{where}: the `exit` {way} of "
                           f"{abs(climb_ft):g} ft over {over}, {length_m / 1852.0:.1f} NM, is "
                           f"{angle:.1f}°, steeper than `defaults.{limit_key}` "
                           f"({defaults[limit_key]:g}°)")
        speed_kt = exit_speed_kt
        alt_ft += climb_ft


def _check_leg_time(check: _Checker, pattern: _Map, where: str, speed_kt: float,
                    fast_kt: float) -> None:
    """Checks that a racetrack's legs or a raster's lines take at least `MIN_LEG_S`.

    A leg time is flown at the waypoint's speed, so its length is that
    time at speed_kt; the leg is flown in the shortest time at fast_kt,
    the faster of the pattern's two speeds [kt].
    """
    if pattern["type"] == "raster":
        key, what = "line_length_nm", "a line"
        leg_m = float(pattern[key]) * 1852.0
    elif pattern["type"] == "racetrack":
        key = "leg_length_nm" if "leg_length_nm" in pattern else "leg_time_min"
        what = "a leg"
        leg_m = (float(pattern[key]) * 1852.0 if key == "leg_length_nm"
                 else float(pattern.get(key, 1.0)) * 60.0 * speed_kt * 0.514444)
    else:
        return
    fast_mps = fast_kt * 0.514444
    if fast_mps <= 0.0 or leg_m / fast_mps >= MIN_LEG_S:
        return
    line = pattern.key_lines.get(key, pattern.line)
    # Rounded so the message holds: the time down, never showing 10.0 s
    # for a leg that fails, and the shortest length up, so giving it passes.
    took_s = math.floor(leg_m / fast_mps * 10.0) / 10.0
    min_nm = math.ceil(MIN_LEG_S * fast_mps / 1852.0 * 100.0) / 100.0
    check.fail(line, f"{where}: {what} of {leg_m / 1852.0:.2f} NM takes "
                     f"{took_s:.1f} s at {fast_kt:g} kt; it must take at least "
                     f"{MIN_LEG_S:g} s, {min_nm:.2f} NM, so the aircraft "
                     f"rolls level between the turns")


def _check_loiter(check: _Checker, phase: _Map, where: str) -> None:
    loiter = phase["loiter"]
    if not isinstance(loiter, _Map):
        check.fail(phase.key_lines["loiter"], f"{where}: `loiter` must be a mapping of keys")
    where = f"{where}, `loiter`"
    known = ("n_turns", "bank_angle_deg", "direction")
    check.number(loiter, "n_turns", where, known=known, above=0, whole=True)
    check.number(loiter, "bank_angle_deg", where, known=known, above=0, below=90)
    direction = loiter.get("direction", "right")
    if direction not in ("right", "left"):
        check.fail(loiter.key_lines["direction"],
                   f"{where}: `direction` must be right or left, not {direction!r}")


def read_imu_spec(path: str | Path) -> dict:
    """Reads and checks an IMU-spec YAML file.

    Args:
        path: The IMU-spec file.

    Returns:
        dict: The parsed spec.

    Raises:
        ConfigError: If the file can't be read or breaks a rule of the
            IMU-spec reference: a missing required key, a value that is not
            a number or is below 0, or a correlation time that is not above 0.
    """
    check = _Checker(Path(path).name)
    data = check.load(path)
    for name in ("gyro", "accel", "alignment", "baro"):
        required = _IMU_SECTIONS.get(name, ())
        section = check.section(data, name, required=bool(required))
        if section is None:
            continue
        known = required + _IMU_OPTIONAL[name]
        for key in known:
            check.number(section, key, f"`{name}`", required=key in required,
                         known=known, minimum=0,
                         above=0 if key in _ABOVE_ZERO else None)
    return data
