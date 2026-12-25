"""Checks a mission before a Monte Carlo run: each phase, the limits, how close to each waypoint."""

from pathlib import Path

import numpy as np

from ins_sim.config.checks import read_mission
from ins_sim.config.mission import build, mission_from_dict
from ins_sim.core.earth_model import wgs84_radii
from ins_sim.trajectory.preview import leg_summary

MISSION = Path(__file__).parent / "missions" / "training_sortie.yaml"
FT, KT, NM = 0.3048, 0.514444, 1852.0

mission = mission_from_dict(read_mission(MISSION))
truth = build(mission, tau_i=1.0).truth
summary = leg_summary(mission, tau_i=1.0)

print("Phase                        Time  Distance  Speed at the end")
for phase, leg in zip(mission.phases, summary.legs):
    name = f"{phase.TYPE} ({phase.label})" if phase.label else phase.TYPE
    print(f"{name:24s} {leg.duration / 60:5.1f} min  {leg.distance / NM:5.1f} NM"
          f"  {leg.speed_end / KT:5.0f} kt")
print(f"{'Whole flight':24s} {summary.duration / 60:5.1f} min  {summary.distance / NM:5.1f} NM")

speed = np.linalg.norm(truth.v_eb_n, axis=1)
bank, pitch = np.rad2deg(truth.euler_nb[:, 0]), np.rad2deg(truth.euler_nb[:, 1])
print(f"\nHighest altitude {truth.h_b.max() / FT:.0f} ft, top speed {speed.max() / KT:.0f} kt")
print(f"Steepest bank {np.abs(bank).max():.0f} deg, pitch {pitch.min():.1f} to {pitch.max():.1f} deg\n")

# How close the track first passes each waypoint, from the latitude and
# longitude differences converted to metres with the WGS-84 radii of curvature.
# A pattern can bring the aircraft back over its fix later, at another altitude.
waypoints = [phase for phase in mission.phases if phase.TYPE == "waypoint"]
for n, wp in enumerate(waypoints, start=1):
    L_wp, lambda_wp = np.deg2rad(wp.lat_deg), np.deg2rad(wp.lon_deg)
    R_N, R_E = wgs84_radii(L_wp)
    miss = np.hypot((truth.L_b - L_wp) * R_N,
                    (truth.lambda_b - lambda_wp) * R_E * np.cos(L_wp))
    near = np.flatnonzero(miss < 500.0)
    if near.size:                               # the first time within 500 m
        near = near[:np.flatnonzero(np.diff(near, append=np.inf) > 1)[0] + 1]
        k = near[miss[near].argmin()]
    else:
        k = miss.argmin()
    print(f"{wp.label or f'Waypoint {n}'}: passes {miss[k]:.0f} m from the fix at {truth.t[k] / 60:.1f} min, "
          f"at {truth.h_b[k] / FT:.0f} ft (planned {wp.alt_ft:.0f} ft)")
