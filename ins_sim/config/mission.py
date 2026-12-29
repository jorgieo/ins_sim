"""A mission as Python objects: the model that the mission planner edits.

Each class mirrors a part of a format 2 mission file, with the same field
names and units as the file's keys (degrees, feet, knots, metres and
seconds), so a mission can be read, changed and written back unchanged.
The module has no Qt dependency.

`mission_from_dict` builds a `Mission` from the mapping that
`ins_sim.config.checks.read_mission` returns, which is always format 2,
and `dump_mission` writes a `Mission` as format 2 YAML. `validate` checks
a `Mission` against the rules of the mission reference, and `build` flies
it, both from the YAML `dump_mission` writes, so a mission in memory meets
exactly the rules a file does:

Examples:
    >>> from ins_sim.config import default_trajectory_path
    >>> from ins_sim.config.checks import read_mission
    >>> from ins_sim.config.mission import mission_from_dict
    >>> mission = mission_from_dict(read_mission(default_trajectory_path()))
    >>> mission.start.runway.runway, mission.defaults.bank_angle_deg
    ('08', 25.0)
    >>> [phase.TYPE for phase in mission.phases][:3]
    ['ground_roll', 'takeoff', 'climb']
"""

import math
from dataclasses import dataclass, field, fields
from typing import TYPE_CHECKING, ClassVar, Union

import yaml

if TYPE_CHECKING:       # imported only for type checking: it needs NumPy and SciPy
    from ins_sim.trajectory.kinematics import MissionTrajectory

__all__ = [
    "Mission", "Defaults", "Site", "RunwayRef", "OnGround", "Airborne", "GroundRoll", "Takeoff",
    "Climb", "Waypoint", "Orbit", "Racetrack", "FigureEight", "Raster", "PatternExit",
    "Landing", "Approach", "Touchdown", "LandingAssessment", "Pattern",
    "SpeedRamp", "Phase", "Start", "mission_from_dict", "dump_mission", "validate", "build",
]


# --------------------------------------------------------------------------
# Settings and the start
# --------------------------------------------------------------------------

@dataclass(kw_only=True)
class Defaults:
    """Settings that several phases share: the file's `defaults`.

    Attributes:
        bank_angle_deg: Bank angle of the turn onto each waypoint leg [deg].
        max_climb_angle_deg: Steepest climb a phase may fly [deg].
        max_descent_angle_deg: Steepest descent a phase may fly [deg].
        path: The path of a waypoint leg that gives none: "rhumb", a constant
            heading, or "great_circle", the shortest way.
        decision_height_ft: The gate of a landing whose `assess` gives none:
            where the glide path is this high above the threshold [ft].
        azimuth_limit_deg: The azimuth limit of such a landing [deg], or
            None for the width of the runway's localizer at the gate.
        elevation_limit_deg: The elevation limit of such a landing [deg].
    """

    bank_angle_deg: float = 25.0
    max_climb_angle_deg: float = 15.0
    max_descent_angle_deg: float = 6.0
    path: str = "rhumb"
    decision_height_ft: float = 200.0
    azimuth_limit_deg: float | None = None
    elevation_limit_deg: float = 0.7


@dataclass(kw_only=True)
class Site:
    """A place on the ground to start from or land at: a runway end, a field or a road.

    Attributes:
        lat_deg: Latitude, positive north [deg].
        lon_deg: Longitude, positive east [deg].
        elevation_ft: Elevation above mean sea level [ft].
        heading_deg: Runway heading, clockwise from true north [deg].
    """

    lat_deg: float
    lon_deg: float
    elevation_ft: float
    heading_deg: float


@dataclass(kw_only=True)
class RunwayRef:
    """A runway end in the runway table, by its airport and runway idents.

    The table gives the threshold's position, elevation and true heading;
    see `ins_sim.config.runways.find_runway`.

    Attributes:
        airport: The airport ident, such as TJBQ.
        runway: The runway end's ident, such as 08.
        elevation_ft: Elevation above mean sea level [ft], given only for a
            runway end that has none in the table.
    """

    airport: str
    runway: str
    elevation_ft: float | None = None


@dataclass(kw_only=True)
class OnGround:
    """A start from rest on the ground; the first phase is a `GroundRoll`.

    Give exactly one of `site` and `runway`.

    Attributes:
        site: Where the ground roll starts, and its heading.
        runway: A runway end from the runway table, in place of a site.
    """

    site: Site | None = None
    runway: RunwayRef | None = None


@dataclass(kw_only=True)
class Airborne:
    """A start in flight; the mission has no `GroundRoll` or `Takeoff`.

    Attributes:
        lat_deg: Latitude, positive north [deg].
        lon_deg: Longitude, positive east [deg].
        alt_ft: Altitude above mean sea level [ft].
        heading_deg: Heading, clockwise from true north [deg].
        speed_kt: Speed [kt].
    """

    lat_deg: float
    lon_deg: float
    alt_ft: float
    heading_deg: float
    speed_kt: float


Start = Union[OnGround, Airborne]


# --------------------------------------------------------------------------
# Phases
# --------------------------------------------------------------------------

@dataclass(kw_only=True)
class GroundRoll:
    """Accelerates from rest along the runway heading.

    Attributes:
        run_length_m: Distance covered while accelerating [m].
        speed_final_kt: Speed at the end of the roll [kt].
        label: A short name for the phase, or None.
    """

    TYPE: ClassVar[str] = "ground_roll"
    run_length_m: float
    speed_final_kt: float
    label: str | None = None


@dataclass(kw_only=True)
class Takeoff:
    """Pitches up for lift-off on the runway heading while the speed changes.

    Attributes:
        pitch_deg: Pitch at the end of the phase [deg].
        speed_kt: Speed at the end of the phase [kt].
        duration_s: Duration [s].
        label: A short name for the phase, or None.
    """

    TYPE: ClassVar[str] = "takeoff"
    pitch_deg: float
    speed_kt: float
    duration_s: float
    label: str | None = None


@dataclass(kw_only=True)
class Climb:
    """Climbs or descends straight ahead to an altitude.

    Attributes:
        pitch_deg: Flight-path angle; only its size is used [deg].
        speed_kt: Speed along the flight path [kt].
        to_altitude_ft: Target altitude above mean sea level [ft].
        label: A short name for the phase, or None.
    """

    TYPE: ClassVar[str] = "climb"
    pitch_deg: float
    speed_kt: float
    to_altitude_ft: float
    label: str | None = None


@dataclass(kw_only=True)
class PatternExit:
    """The altitude and speed a pattern ends on: the file's `exit` in a `pattern`.

    Attributes:
        alt_ft: Altitude at the end, above mean sea level [ft], or None to keep it.
        speed_kt: Speed at the end [kt], or None to keep it.
        change: 'spread' to change steadily over the whole pattern, or
            'last_leg' over its last leg: an orbit's or a figure-eight's
            last circle, a racetrack's last inbound leg or a raster's last
            line.
    """

    alt_ft: float | None = None
    speed_kt: float | None = None
    change: str = "spread"


@dataclass(kw_only=True)
class Orbit:
    """A pattern of whole circles, entered at its waypoint: the file's `pattern: {type: orbit}`.

    Attributes:
        turns: Number of full circles.
        direction: 'right' (clockwise seen from above) or 'left'.
        bank_angle_deg: Bank angle of the circles [deg], or None for
            `defaults.bank_angle_deg`. With the speed, it sets their radius.
        exit: The altitude and speed it ends on, or None to keep both.
    """

    TYPE: ClassVar[str] = "orbit"
    turns: int
    direction: str = "right"
    bank_angle_deg: float | None = None
    exit: PatternExit | None = None


@dataclass(kw_only=True)
class Racetrack:
    """Laps of a racetrack whose inbound leg ends at its waypoint: `pattern: {type: racetrack}`.

    Attributes:
        laps: Number of laps.
        inbound_course_deg: Course of the inbound leg, true [deg], or None
            for the course flown to the waypoint.
        leg_time_min: Time on the outbound leg [min], or None. Without it
            or `leg_length_nm`, 1 minute.
        leg_length_nm: Length of the outbound leg [NM], or None.
        turns: Direction of the turns, 'right' or 'left'.
        bank_angle_deg: Bank angle of the turns [deg], or None for
            `defaults.bank_angle_deg`.
        exit: The altitude and speed it ends on, or None to keep both.
    """

    TYPE: ClassVar[str] = "racetrack"
    inbound_course_deg: float | None = None
    leg_time_min: float | None = None
    leg_length_nm: float | None = None
    turns: str = "right"
    laps: int
    bank_angle_deg: float | None = None
    exit: PatternExit | None = None


@dataclass(kw_only=True)
class FigureEight:
    """Loops of a figure-eight through its waypoint: `pattern: {type: figure_eight}`.

    Two circles touch at the waypoint, one on each side of the axis; each
    loop flies around both.

    Attributes:
        axis_deg: Heading through the waypoint, true [deg], or None for the
            course flown to it.
        loops: Number of loops.
        first_turn: Direction of the first circle, 'right' or 'left'.
        bank_angle_deg: Bank angle of the circles [deg], or None for
            `defaults.bank_angle_deg`.
        exit: The altitude and speed it ends on, or None to keep both.
    """

    TYPE: ClassVar[str] = "figure_eight"
    axis_deg: float | None = None
    loops: int
    first_turn: str = "right"
    bank_angle_deg: float | None = None
    exit: PatternExit | None = None


@dataclass(kw_only=True)
class Raster:
    """A raster survey of parallel lines, the first from its waypoint: `pattern: {type: raster}`.

    Each line is flown the other way from the last, `line_spacing_m` to
    the side of the first turn; the turns are U-turns, or bulb turns
    when the lines are closer than two turn radii.

    Attributes:
        track_deg: Heading of the first line, true [deg], or None for the
            course flown to the waypoint.
        line_length_nm: Length of a line [NM].
        line_spacing_m: Distance between neighbouring lines [m].
        lines: Number of lines.
        first_turn: Direction of the first turn, and the side of the
            second line, 'right' or 'left'.
        bank_angle_deg: Bank angle of the turns [deg], or None for
            `defaults.bank_angle_deg`.
        exit: The altitude and speed it ends on, or None to keep both.
    """

    TYPE: ClassVar[str] = "raster"
    track_deg: float | None = None
    line_length_nm: float
    line_spacing_m: float
    lines: int
    first_turn: str = "right"
    bank_angle_deg: float | None = None
    exit: PatternExit | None = None


#: The patterns a waypoint can fly.
Pattern = Union[Orbit, Racetrack, FigureEight, Raster]


@dataclass(kw_only=True)
class Waypoint:
    """Turns toward a fix and flies to it, changing altitude on the way.

    Attributes:
        lat_deg: Latitude of the fix, positive north [deg].
        lon_deg: Longitude of the fix, positive east [deg].
        alt_ft: Altitude at the end of the leg, above mean sea level [ft].
        speed_kt: Speed on the leg [kt], or None to keep the current speed.
        path: The leg's path, "rhumb" or "great_circle", or None for
            `defaults.path`.
        pattern: A pattern entered at the fix, or None.
        label: A short name for the phase, or None.
    """

    TYPE: ClassVar[str] = "waypoint"
    lat_deg: float
    lon_deg: float
    alt_ft: float
    speed_kt: float | None = None
    path: str | None = None
    pattern: Pattern | None = None
    label: str | None = None


@dataclass(kw_only=True)
class SpeedRamp:
    """Changes speed steadily, keeping the heading and altitude.

    Give `speed_end_kt` or `speed_end_mach`; the Mach number is used when a
    file gives both.

    Attributes:
        duration_s: Duration [s].
        speed_end_kt: Speed at the end of the phase [kt], or None.
        speed_end_mach: Mach number at the end of the phase, or None.
        label: A short name for the phase, or None.
    """

    TYPE: ClassVar[str] = "speed_ramp"
    duration_s: float
    speed_end_kt: float | None = None
    speed_end_mach: float | None = None
    label: str | None = None


@dataclass(kw_only=True)
class Approach:
    """The straight-in approach of a landing: the file's `approach`.

    Attributes:
        final_length_nm: Length of the straight final, from the final
            approach fix to the threshold [NM].
        glide_path_deg: Angle of the glide path below the horizontal [deg].
        speed_kt: Speed on the final [kt].
        threshold_crossing_height_ft: Height of the glide path over the
            threshold [ft].
    """

    final_length_nm: float = 5.0
    glide_path_deg: float = 3.0
    speed_kt: float
    threshold_crossing_height_ft: float = 50.0


@dataclass(kw_only=True)
class Touchdown:
    """Where and how fast a landing touches down: the file's `touchdown`.

    Attributes:
        distance_m: Where it touches down, past the threshold along the
            runway [m].
        speed_kt: Speed at touchdown [kt].
    """

    distance_m: float = 400.0
    speed_kt: float


@dataclass(kw_only=True)
class LandingAssessment:
    """The gate and limits a landing is judged by: the file's `assess`.

    The aim point is where the glide path meets the runway, short of the
    touchdown. A value of None is taken from the mission's `Defaults`.

    Attributes:
        decision_height_ft: The gate is where the glide path is this high
            above the threshold [ft].
        azimuth_limit_deg: Largest azimuth error, seen from the aim point,
            either side of the final approach course [deg].
        elevation_limit_deg: Largest elevation error, seen from the aim
            point, above or below the glide path [deg].
    """

    decision_height_ft: float | None = None
    azimuth_limit_deg: float | None = None
    elevation_limit_deg: float | None = None


@dataclass(kw_only=True)
class Landing:
    """A straight-in approach and landing on a runway or at a site.

    Give exactly one of `runway` and `site`.

    Attributes:
        runway: A runway end from the runway table, or None.
        site: Where the threshold is, the runway's elevation and heading,
            in place of a runway.
        approach: The final and its glide path.
        touchdown: Where it touches down, and the speed there.
        after_touchdown: 'stop' to roll out to a stop, 'touch_and_go' to
            take off again, or 'end' to end the mission at touchdown.
        rollout_decel_mps2: Deceleration on a stop's rollout [m/s²], or
            None for 2.
        assess: The gate and limits for the landing-success estimate, or
            None for the mission's `Defaults`.
        label: A short name for the phase, or None.
    """

    TYPE: ClassVar[str] = "landing"
    runway: RunwayRef | None = None
    site: Site | None = None
    approach: Approach
    touchdown: Touchdown
    after_touchdown: str = "stop"
    rollout_decel_mps2: float | None = None
    assess: LandingAssessment | None = None
    label: str | None = None


Phase = Union[GroundRoll, Takeoff, Climb, Waypoint, SpeedRamp, Landing]

_PHASE_CLASSES = {cls.TYPE: cls for cls in (GroundRoll, Takeoff, Climb, Waypoint, SpeedRamp,
                                            Landing)}


# --------------------------------------------------------------------------
# The mission
# --------------------------------------------------------------------------

@dataclass(kw_only=True)
class Mission:
    """A whole mission, as a format 2 file describes it.

    Attributes:
        start: Where and how the mission starts.
        phases: The flight, in the order it is flown.
        defaults: Settings that several phases share.
        dt_s: The file's `simulation_time.dt_s` [s], or None. Only a
            script that gives no time step of its own uses it.
        name: Free text, or None.
        description: Free text describing the mission, or None.
    """

    FORMAT: ClassVar[int] = 2
    start: Start
    phases: list[Phase] = field(default_factory=list)
    defaults: Defaults = field(default_factory=Defaults)
    dt_s: float | None = None
    name: str | None = None
    description: str | None = None


def _number(value) -> float:
    return float(value)


def _optional_number(mapping, key, above=None) -> float | None:
    """A value the reader may have left unchecked, kept only when it is usable.

    `read_mission` doesn't check a value it won't use, such as `dt_s` when
    the caller gives a time step, or `speed_end_kt` next to
    `speed_end_mach`; anything but a finite number (above `above`, when
    given) becomes None here, as the reader ignores it.
    """
    value = mapping.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    if above is not None and value <= above:
        return None
    return float(value)


def _start(cfg) -> Start:
    start = cfg["start"]
    if "airborne" in start:
        a = start["airborne"]
        return Airborne(lat_deg=_number(a["lat_deg"]), lon_deg=_number(a["lon_deg"]),
                        alt_ft=_number(a["alt_ft"]), heading_deg=_number(a["heading_deg"]),
                        speed_kt=_number(a["speed_kt"]))
    g = start["on_ground"]
    if "runway" in g:
        # The reader also fills in the runway end's site; the model keeps
        # the reference, so the mission is written back as it was read.
        r = g["runway"]
        return OnGround(runway=RunwayRef(airport=str(r["airport"]), runway=str(r["runway"]),
                                         elevation_ft=_optional_number(r, "elevation_ft")))
    return OnGround(site=Site(lat_deg=_number(g["lat_deg"]), lon_deg=_number(g["lon_deg"]),
                              elevation_ft=_number(g["elevation_ft"]),
                              heading_deg=_number(g["heading_deg"])))


def _pattern(p) -> Pattern:
    bank = _optional_number(p, "bank_angle_deg")
    e = p.get("exit")
    exit_ = None if e is None else PatternExit(
        alt_ft=_optional_number(e, "alt_ft"), speed_kt=_optional_number(e, "speed_kt"),
        change=e.get("change", "spread"))
    if p["type"] == "orbit":
        return Orbit(turns=int(p["turns"]), direction=p.get("direction", "right"),
                     bank_angle_deg=bank, exit=exit_)
    if p["type"] == "figure_eight":
        return FigureEight(axis_deg=_optional_number(p, "axis_deg"), loops=int(p["loops"]),
                           first_turn=p.get("first_turn", "right"), bank_angle_deg=bank,
                           exit=exit_)
    if p["type"] == "raster":
        return Raster(track_deg=_optional_number(p, "track_deg"),
                      line_length_nm=_number(p["line_length_nm"]),
                      line_spacing_m=_number(p["line_spacing_m"]), lines=int(p["lines"]),
                      first_turn=p.get("first_turn", "right"), bank_angle_deg=bank, exit=exit_)
    return Racetrack(inbound_course_deg=_optional_number(p, "inbound_course_deg"),
                     leg_time_min=_optional_number(p, "leg_time_min"),
                     leg_length_nm=_optional_number(p, "leg_length_nm"),
                     turns=p.get("turns", "right"), laps=int(p["laps"]), bank_angle_deg=bank,
                     exit=exit_)


def _phase(p) -> Phase:
    cls = _PHASE_CLASSES[p["type"]]
    label = p.get("label")
    if cls is GroundRoll:
        return GroundRoll(run_length_m=_number(p["run_length_m"]),
                          speed_final_kt=_number(p["speed_final_kt"]), label=label)
    if cls is Takeoff:
        return Takeoff(pitch_deg=_number(p["pitch_deg"]), speed_kt=_number(p["speed_kt"]),
                       duration_s=_number(p["duration_s"]), label=label)
    if cls is Climb:
        return Climb(pitch_deg=_number(p["pitch_deg"]), speed_kt=_number(p["speed_kt"]),
                     to_altitude_ft=_number(p["to_altitude_ft"]), label=label)
    if cls is Waypoint:
        pattern = p.get("pattern")
        return Waypoint(
            lat_deg=_number(p["lat_deg"]), lon_deg=_number(p["lon_deg"]),
            alt_ft=_number(p["alt_ft"]), speed_kt=_optional_number(p, "speed_kt"),
            path=p.get("path"),
            pattern=None if pattern is None else _pattern(pattern), label=label)
    if cls is Landing:
        return _landing(p, label)
    return SpeedRamp(duration_s=_number(p["duration_s"]),
                     speed_end_kt=_optional_number(p, "speed_end_kt", above=0),
                     speed_end_mach=_optional_number(p, "speed_end_mach"), label=label)


def _landing(p, label) -> Landing:
    # The reader also puts a runway's threshold in `site`; the model keeps
    # the reference, so the mission is written back as it was read.
    runway = site = None
    if "runway" in p:
        r = p["runway"]
        runway = RunwayRef(airport=str(r["airport"]), runway=str(r["runway"]),
                           elevation_ft=_optional_number(r, "elevation_ft"))
    else:
        g = p["site"]
        site = Site(lat_deg=_number(g["lat_deg"]), lon_deg=_number(g["lon_deg"]),
                    elevation_ft=_number(g["elevation_ft"]), heading_deg=_number(g["heading_deg"]))

    def section(cls, key):
        given = p.get(key) or {}
        return cls(**{f.name: _number(given[f.name]) for f in fields(cls) if f.name in given})
    return Landing(runway=runway, site=site, approach=section(Approach, "approach"),
                   touchdown=section(Touchdown, "touchdown"),
                   after_touchdown=p.get("after_touchdown", "stop"),
                   rollout_decel_mps2=_optional_number(p, "rollout_decel_mps2"),
                   assess=None if "assess" not in p else section(LandingAssessment, "assess"),
                   label=label)


def mission_from_dict(cfg: dict) -> Mission:
    """Builds a `Mission` from a checked format 2 mission mapping.

    Args:
        cfg: The mapping `ins_sim.config.checks.read_mission` returns,
            which is format 2 even for a format 1 file, with every default
            filled in. It is not checked again.

    Returns:
        Mission: The mission. Numbers become floats, except an orbit's
            `turns`, a racetrack's `laps`, a figure-eight's `loops` and a
            raster's `lines`, ints. Keys the model doesn't know are left out, as the reader
            ignores them. So is a value the reader leaves unchecked because
            it won't use it: a `dt_s` that is not a number above 0, or a
            `speed_end_kt` that is not a number above 0 next to a
            `speed_end_mach`. A `name` that YAML read as a number or a date
            becomes text.
    """
    defaults = cfg.get("defaults") or {}
    sim = cfg.get("simulation_time") or {}
    name = cfg.get("name")
    return Mission(
        start=_start(cfg),
        phases=[_phase(p) for p in cfg["phases"]],
        defaults=Defaults(**{f.name: defaults[f.name] if f.name == "path"
                             else _number(defaults[f.name]) for f in fields(Defaults)
                             if defaults.get(f.name) is not None}),
        dt_s=_optional_number(sim, "dt_s", above=0),
        name=None if name is None else str(name),
        description=cfg.get("description"),
    )


# --------------------------------------------------------------------------
# Writing
# --------------------------------------------------------------------------

class _Dumper(yaml.SafeDumper):
    """Block style, with each list item indented under its key."""

    def increase_indent(self, flow=False, indentless=False):
        return super().increase_indent(flow, False)


def _represent_str(dumper, text):
    # Multi-line text, such as a description, as a literal block. Text of
    # digits only, such as runway 08, in quotes: other YAML readers would
    # take `08` as the number 8.
    style = "|" if "\n" in text else '"' if text.isdigit() else None
    return dumper.represent_scalar("tag:yaml.org,2002:str", text, style=style)


_Dumper.add_representer(str, _represent_str)


def _fields(obj) -> dict:
    """An object's fields in class order, without those that are None."""
    out = {}
    for f in fields(obj):
        value = getattr(obj, f.name)
        if value is None:
            continue
        if hasattr(value, "__dataclass_fields__"):
            # A nested object with a type, such as a pattern, writes it first.
            value = {**({"type": value.TYPE} if hasattr(value, "TYPE") else {}), **_fields(value)}
        out[f.name] = value
    return out


def _phase_dict(phase) -> dict:
    # `type` first, then the label, then the phase's own keys in class order.
    keys = _fields(phase)
    label = keys.pop("label", None)
    return {"type": phase.TYPE, **({} if label is None else {"label": label}), **keys}


def _start_dict(start) -> dict:
    if isinstance(start, Airborne):
        return {"airborne": _fields(start)}
    # Both or neither are written as they are, so `validate` reports them.
    site = {} if start.site is None else _fields(start.site)
    runway = {} if start.runway is None else {"runway": _fields(start.runway)}
    return {"on_ground": {**runway, **site}}


def dump_mission(mission: Mission) -> str:
    """Writes a mission as format 2 YAML.

    The text is block style, with the keys in a fixed order: `format`,
    `name`, `description`, `start`, `defaults`, `simulation_time` and
    `phases`; in each phase `type`, then `label`, then the phase's keys in
    the order of its class's fields (for a speed ramp `duration_s` first,
    as the packaged mission writes it). Keys whose value is None are left
    out, and every default is written. Floats are written in their shortest
    exact form, so they read back to the same value; multi-line text is
    written as a literal block.

    Args:
        mission: The mission.

    Returns:
        str: The YAML text, which `read_mission` accepts.

    Examples:
        A mission that starts in the air and flies to one fix:

        >>> from ins_sim.config.mission import Airborne, Mission, Waypoint, dump_mission
        >>> mission = Mission(
        ...     start=Airborne(lat_deg=18.5, lon_deg=-67.0, alt_ft=5000.0,
        ...                    heading_deg=90.0, speed_kt=250.0),
        ...     phases=[Waypoint(lat_deg=18.6, lon_deg=-66.9, alt_ft=6000.0, label="Box")],
        ...     dt_s=0.1, name="Survey")
        >>> print(dump_mission(mission), end="")
        format: 2
        name: Survey
        start:
          airborne:
            lat_deg: 18.5
            lon_deg: -67.0
            alt_ft: 5000.0
            heading_deg: 90.0
            speed_kt: 250.0
        defaults:
          bank_angle_deg: 25.0
          max_climb_angle_deg: 15.0
          max_descent_angle_deg: 6.0
          path: rhumb
          decision_height_ft: 200.0
          elevation_limit_deg: 0.7
        simulation_time:
          dt_s: 0.1
        phases:
          - type: waypoint
            label: Box
            lat_deg: 18.6
            lon_deg: -66.9
            alt_ft: 6000.0
    """
    doc = {"format": Mission.FORMAT}
    if mission.name is not None:
        doc["name"] = mission.name
    if mission.description is not None:
        doc["description"] = mission.description
    doc["start"] = _start_dict(mission.start)
    doc["defaults"] = _fields(mission.defaults)
    doc["simulation_time"] = {} if mission.dt_s is None else {"dt_s": mission.dt_s}
    doc["phases"] = [_phase_dict(p) for p in mission.phases]
    return yaml.dump(doc, Dumper=_Dumper, sort_keys=False, default_flow_style=False,
                     allow_unicode=True, width=1000)


# --------------------------------------------------------------------------
# Checking and building
# --------------------------------------------------------------------------

def _checked(mission: Mission, name: str, need_dt: bool, nav_frame: str) -> dict:
    # Imported here: ins_sim.config.checks needs nothing from this module.
    from ins_sim.config.checks import read_mission_text
    return read_mission_text(dump_mission(mission), name, need_dt=need_dt, nav_frame=nav_frame)


def validate(mission: Mission, name: str = "mission.yaml", nav_frame: str = "ned") -> None:
    """Checks a mission against the rules of the mission reference.

    The mission is written with `dump_mission` and checked as
    `ins_sim.config.checks.read_mission_text` checks a file, so it passes
    exactly when a saved copy would load. Messages name the phase, by its
    label when it has one; their line numbers count lines of the written
    YAML.

    Args:
        mission: The mission.
        name: The name the messages give the mission. Defaults to
            "mission.yaml".
        nav_frame: The frame it will be flown in, "ned" or "wander"; only
            "wander" can have a position at a pole. Defaults to "ned".

    Raises:
        ConfigError: If the mission breaks a rule, naming the first one.

    Examples:
        >>> from ins_sim.config.mission import Airborne, Climb, Mission, validate
        >>> mission = Mission(
        ...     start=Airborne(lat_deg=18.5, lon_deg=-67.0, alt_ft=5000.0,
        ...                    heading_deg=90.0, speed_kt=250.0),
        ...     phases=[Climb(pitch_deg=0.0, speed_kt=250.0, to_altitude_ft=8000.0,
        ...                   label="Up")])
        >>> validate(mission, name="draft")
        Traceback (most recent call last):
        ...
        ins_sim.config.checks.ConfigError: draft, line 20: phase 1 (climb "Up"): `pitch_deg` must not be 0
    """
    _checked(mission, name, need_dt=False, nav_frame=nav_frame)


def build(mission: Mission, tau_i: float | None = None, oversample: int | None = None,
          nav_frame: str = "ned") -> "MissionTrajectory":
    """Flies a mission, as `build_trajectory` flies a file.

    The mission is checked as `validate` checks it, then built with
    `ins_sim.trajectory.kinematics.build_trajectory_from_config`, so a
    mission and its saved file give the same truth.

    Args:
        mission: The mission.
        tau_i: Sample interval [s]. When None, the mission's `dt_s`.
        oversample: As for `build_trajectory`.
        nav_frame: As for `build_trajectory`: "ned", or "wander" for a
            mission near or over a pole. Defaults to "ned".

    Returns:
        MissionTrajectory: (truth, v_sprint, R_turn), as `build_trajectory`
            returns it.

    Raises:
        ConfigError: If the mission breaks a rule of the mission reference,
            or `tau_i` is None and the mission has no `dt_s`.
    """
    from ins_sim.trajectory.kinematics import build_trajectory_from_config
    cfg = _checked(mission, "mission.yaml", need_dt=tau_i is None, nav_frame=nav_frame)
    return build_trajectory_from_config(cfg, tau_i=tau_i, oversample=oversample,
                                        nav_frame=nav_frame)
