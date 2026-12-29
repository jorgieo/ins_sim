"""A fast preview of a mission's flown track, for drawing it on a map.

`preview_track` flies a mission's phases with the same code as
`ins_sim.config.mission.build`, at the same time step, but leaves out the
attitude and the IMU outputs, which take most of a build's time. Its points
are the truth's own positions, thinned to the spacing asked for.
`leg_summary` gives the distance, duration and speeds of each phase of the
same flight.

The phases are not flown at that coarser spacing, because the step changes
the path itself: phases last whole steps, the position is stepped forward
from each sample's velocity, and a raster's turns leave a margin of two
steps' flight.
"""

from typing import NamedTuple

import numpy as np

from ins_sim.config.checks import read_mission_text
from ins_sim.config.mission import Mission, dump_mission
from ins_sim.core.earth_model import wgs84_radii
from ins_sim.core.wander import _ned_states
from ins_sim.trajectory.kinematics import _fly_phases, _fly_wander

__all__ = ["TrackPreview", "PatternOutline", "LegSummary", "Leg", "preview_track", "leg_summary"]


class PatternOutline(NamedTuple):
    """The track of one waypoint pattern, from its fix to its end.

    It includes the turns that join the pattern, when the aircraft
    reaches the fix on another course.

    Attributes:
        phase: Index in the mission's `phases` of the waypoint that flies it.
        type: The pattern's type: "orbit", "racetrack", "figure_eight" or
            "raster".
        L_b: Geodetic latitude, shape (K,) [rad].
        lambda_b: Longitude, shape (K,) [rad].
    """

    phase: int
    type: str
    L_b: np.ndarray
    lambda_b: np.ndarray


class Leg(NamedTuple):
    """One phase of a mission, as it is flown.

    Attributes:
        distance: Horizontal distance flown, turns and patterns included [m].
        duration: Time it takes [s].
        speed_start: Speed along the path at its start [m/s].
        speed_end: Speed along the path at its end [m/s].
    """

    distance: float
    duration: float
    speed_start: float
    speed_end: float


class LegSummary(NamedTuple):
    """The phases of a mission in numbers, and the whole flight's totals.

    The distances and durations are those of the truth. The speeds are the
    mission's, so each phase starts at the speed the one before it ended
    at: the truth smooths its velocity over a few seconds, so where the
    speed changes at the end of a phase, it is a few knots off them there.

    Attributes:
        legs: One `Leg` per phase, in order.
        distance: Horizontal distance of the whole flight [m]. After an
            airborne start it includes the level flight of about 8 s before
            the first phase, so it is more than the legs' sum; so is
            `duration`.
        duration: Duration of the whole flight [s].
    """

    legs: list[Leg]
    distance: float
    duration: float


class TrackPreview(NamedTuple):
    """The flown track of a mission, without attitude or IMU outputs.

    Attributes:
        t: Time of each point, shape (N,) [s].
        L_b: Geodetic latitude, shape (N,) [rad].
        lambda_b: Longitude, shape (N,) [rad].
        h_b: Geodetic height, shape (N,) [m].
        phase_start: Index of the point each phase starts at, one per
            phase, shape (P,). A phase ends where the next one starts, and
            the last at the last point. The first is above 0 after an
            airborne start, which flies level for about 8 s before it.
        patterns: The outline of each waypoint pattern, in the order flown.
        summary: What `leg_summary` returns for the mission.
    """

    t: np.ndarray
    L_b: np.ndarray
    lambda_b: np.ndarray
    h_b: np.ndarray
    phase_start: np.ndarray
    patterns: list[PatternOutline]
    summary: LegSummary


def _check_step(name, step):
    """Refuses a time step that isn't a finite number above 0."""
    if isinstance(step, bool) or not (np.isfinite(step) and step > 0):
        raise ValueError(f"{name} must be a finite number above 0, not {step!r}")


def _fly(mission, tau_i, nav_frame):
    """Checks a mission and flies its phases: (checked mapping, _Flown, time step [s])."""
    if tau_i is not None:
        _check_step("tau_i", tau_i)
    cfg = read_mission_text(dump_mission(mission), "mission.yaml", need_dt=tau_i is None,
                            nav_frame=nav_frame)
    if tau_i is None:
        tau_i = cfg["simulation_time"]["dt_s"]
    tau_i = float(tau_i)
    return cfg, _fly_phases(cfg, tau_i, nav_frame), tau_i


def _summary(flown, tau_i):
    """The `LegSummary` of phases flown at the time step tau_i [s]."""
    # The truth steps each sample's velocity forward, so the last isn't flown.
    last = len(flown.vel) - 1
    flown_m = np.concatenate([[0.0], np.cumsum(np.hypot(flown.vel[:-1, 0], flown.vel[:-1, 1]))
                              * tau_i])
    legs = [Leg(float(flown_m[end] - flown_m[first]), (end - first) * tau_i, *speeds)
            for first, end, speeds in zip(flown.phase_first, flown.phase_first[1:] + [last],
                                          flown.phase_speeds)]
    return LegSummary(legs, float(flown_m[-1]), last * tau_i)


def _positions(origin, vel, tau_i, nav_frame):
    """Integrates a velocity to (L_b, lambda_b, h_b), as `TruthTrajectory` does.

    In wander axes it takes the truth's own steps, which are slower.

    The truth steps the latitude one sample at a time, because the radii
    depend on it. Here the same sums are taken over whole arrays, and the
    latitude is refined until it agrees with its own radii: they change so
    little with latitude that this takes a few passes.
    """
    if nav_frame == "wander":
        L_b0, lambda_b0 = float(np.radians(origin[0])), float(np.radians(origin[1]))
        C_e_w, h_b, v_eb_w = _fly_wander(vel, L_b0, lambda_b0, origin[2], tau_i,
                                         trapezoidal=False, from_ned=False)
        L_b, lambda_b, *_ = _ned_states(C_e_w, v_eb_w, lambda_b0)
        return L_b, lambda_b, h_b

    def stepped(start, rate):
        return start + tau_i * np.concatenate([[0.0], np.cumsum(rate[:-1])])

    lat0_deg, lon0_deg, h_b0 = origin
    L_b0 = np.radians(lat0_deg)
    h_b = stepped(h_b0, -vel[:, 2])
    L_b = np.full(len(vel), L_b0)
    for _ in range(20):
        last = L_b
        L_b = stepped(L_b0, vel[:, 0] / (wgs84_radii(last)[0] + h_b))
        if np.max(np.abs(L_b - last)) < 1e-13:
            break
    R_E = wgs84_radii(L_b)[1]
    lambda_b = stepped(np.radians(lon0_deg), vel[:, 1] / ((R_E + h_b) * np.cos(L_b)))
    return L_b, lambda_b, h_b


def preview_track(mission: Mission, dt: float = 1.0, tau_i: float | None = None,
                  nav_frame: str = "ned") -> TrackPreview:
    """Flies a mission for its track only, about three to four times faster than `build`.

    The mission is checked as `ins_sim.config.mission.validate` checks it.
    The points are positions of the truth that
    `ins_sim.config.mission.build` gives at the same `tau_i`, at the same
    times. A smaller `tau_i` takes longer; `dt` hardly matters.

    Args:
        mission: The mission.
        dt: Time between points [s], rounded to whole steps of `tau_i`, and
            at least one. The points where a phase or a pattern starts, and
            the last one, are always kept, so some are closer together.
        tau_i: Time step the phases are flown at [s]. When None, the
            mission's `dt_s`.
        nav_frame: The axes the phases are flown in, "ned" or "wander", as for
            `build`. Defaults to "ned".

    Returns:
        TrackPreview: The points, where each phase starts, the patterns'
            outlines, and the summary of the phases.

    Raises:
        ConfigError: If the mission breaks a rule of the mission reference,
            or `tau_i` is None and the mission has no `dt_s`.
        ValueError: If `dt` or a given `tau_i` is not a finite number above 0.

    Examples:
        The packaged mission, whose fourth phase flies an orbit:

        >>> from ins_sim.config import default_trajectory_path
        >>> from ins_sim.config.checks import read_mission
        >>> from ins_sim.config.mission import mission_from_dict
        >>> from ins_sim.trajectory.preview import preview_track
        >>> mission = mission_from_dict(read_mission(default_trajectory_path()))
        >>> track = preview_track(mission)
        >>> len(track.phase_start) == len(mission.phases)
        True
        >>> [(outline.phase, outline.type) for outline in track.patterns]
        [(3, 'orbit'), (5, 'orbit')]
    """
    _check_step("dt", dt)
    cfg, flown, tau_i = _fly(mission, tau_i, nav_frame)
    L_b, lambda_b, h_b = _positions(flown.origin, flown.vel, tau_i, nav_frame)

    last = len(L_b) - 1
    every = max(1, round(min(dt / tau_i, last + 1)))
    ends = [k for _, first, end in flown.patterns for k in (first, end)]
    kept = np.unique(np.concatenate([np.arange(0, last + 1, every),
                                     np.array(flown.phase_first + ends + [last], dtype=int)]))
    t, L_b, lambda_b, h_b = kept * tau_i, L_b[kept], lambda_b[kept], h_b[kept]

    patterns = []
    for phase, first, end in flown.patterns:
        span = slice(np.searchsorted(kept, first), np.searchsorted(kept, end) + 1)
        patterns.append(PatternOutline(phase, cfg["phases"][phase]["pattern"]["type"],
                                       L_b[span], lambda_b[span]))
    return TrackPreview(t, L_b, lambda_b, h_b, np.searchsorted(kept, flown.phase_first),
                        patterns, _summary(flown, tau_i))


def leg_summary(mission: Mission, tau_i: float | None = None,
                nav_frame: str = "ned") -> LegSummary:
    """Flies a mission for each phase's distance, duration and speeds, and the totals.

    `preview_track` gives the same summary with its track, from one flight.

    Args:
        mission: The mission, checked as `ins_sim.config.mission.validate`
            checks it.
        tau_i: Time step the phases are flown at [s]. When None, the
            mission's `dt_s`.
        nav_frame: The axes the phases are flown in, "ned" or "wander", as for
            `build`. Defaults to "ned".

    Returns:
        LegSummary: One `Leg` per phase, and the totals.

    Raises:
        ConfigError: If the mission breaks a rule of the mission reference,
            or `tau_i` is None and the mission has no `dt_s`.
        ValueError: If a given `tau_i` is not a finite number above 0.

    Examples:
        The first phases of the packaged mission, in nautical miles,
        seconds and knots:

        >>> from ins_sim.config import default_trajectory_path
        >>> from ins_sim.config.checks import read_mission
        >>> from ins_sim.config.mission import mission_from_dict
        >>> from ins_sim.trajectory.preview import leg_summary
        >>> mission = mission_from_dict(read_mission(default_trajectory_path()))
        >>> summary = leg_summary(mission)
        >>> for phase, leg in list(zip(mission.phases, summary.legs))[:3]:
        ...     print(f"{phase.TYPE:11} {leg.distance / 1852:5.1f} nm {leg.duration:4.0f} s "
        ...           f"{leg.speed_start / 0.514444:4.0f} to {leg.speed_end / 0.514444:.0f} kt")
        ground_roll   1.0 nm   47 s    0 to 150 kt
        takeoff       1.1 nm   20 s  150 to 250 kt
        climb        13.2 nm  193 s  250 to 250 kt
        >>> round(summary.duration / 60)            # minutes of flight
        77
    """
    _, flown, tau_i = _fly(mission, tau_i, nav_frame)
    return _summary(flown, tau_i)
