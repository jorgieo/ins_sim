"""Figures for the documentation's Theory pages.

Draws the simulator figures that the Theory pages show and the Validation
page does not, into docs/assets/theory/. Called by

    python tools/generate_doc_plots.py --theory

Chart conventions follow validation_figures.py: one series is blue, a
comparison of several uses the categorical order blue, orange, aqua, and
every line carries a direct label as well as a legend entry.
"""

from pathlib import Path

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

import validation_scenarios as v
from validation_figures import EXPORT, LAYOUT, SIM, SIM_2, _line, _save
from ins_sim.config import default_trajectory_path
from ins_sim.config.checks import read_mission_text
from ins_sim.config.mission import mission_from_dict
from ins_sim.core.earth_model import WGS84_A, WGS84_F, normal_gravity, wgs84_radii
from ins_sim.trajectory.kinematics import build_trajectory, build_trajectory_from_config
from ins_sim.trajectory.preview import preview_track

AQUA = "#1baf7a"         # third categorical series
GUIDE = "#8f8d87"        # reference lines and their labels

# WGS-84 constants for the full normal-gravity formula (NGA 2014)
GM = 3.986004418e14                  # Earth's gravitational constant [m³/s²]
OMEGA_WGS84 = 7.292115e-5            # WGS-84 defining rotation rate [rad/s]


def full_normal_gravity(L_b: np.ndarray, h_b: np.ndarray) -> np.ndarray:
    """WGS-84 normal gravity above the ellipsoid, to second order in height [m/s²]."""
    b = WGS84_A * (1.0 - WGS84_F)
    m = OMEGA_WGS84**2 * WGS84_A**2 * b / GM
    sin2_L = np.sin(L_b) ** 2
    g_0 = normal_gravity(L_b, 0.0)
    return g_0 * (1.0 - 2.0 / WGS84_A * (1.0 + WGS84_F + m - 2.0 * WGS84_F * sin2_L) * h_b
                  + 3.0 / WGS84_A**2 * h_b**2)


def truth_imu_figure(out_dir: Path) -> None:
    """The ideal gyro and accelerometer outputs along the packaged mission."""
    truth, _, _ = build_trajectory(str(default_trajectory_path()), tau_i=0.1)
    step = 10                                       # plot one point per second
    t_min = truth.t[::step] / 60.0
    gyro = np.rad2deg(truth.omega_ib_b[::step])     # °/s
    accel = truth.f_ib_b[::step]                    # m/s²
    axes = ["x (forward)", "y (right)", "z (down)"]
    titles = [title for axis in axes for title in (f"Gyro, {axis}", f"Accelerometer, {axis}")]
    fig = make_subplots(rows=3, cols=2, shared_xaxes=True, subplot_titles=titles,
                        vertical_spacing=0.09, horizontal_spacing=0.08)
    for row in range(3):
        fig.add_trace(_line(t_min, gyro[:, row], "Gyro", SIM, width=1.5), row=row + 1, col=1)
        fig.add_trace(_line(t_min, accel[:, row], "Accelerometer", SIM, width=1.5),
                      row=row + 1, col=2)
        fig.update_yaxes(title_text="°/s", row=row + 1, col=1)
        fig.update_yaxes(title_text="m/s²", row=row + 1, col=2)
    fig.update_xaxes(title_text="Time (min)", row=3)
    fig.update_layout(title="What a perfect IMU measures along the packaged mission",
                      showlegend=False, **{**LAYOUT, "margin": dict(l=80, r=30, t=110, b=60)})
    fig.write_image(str(out_dir / "truth_imu.png"), **{**EXPORT, "height": 900})
    print(f"wrote {out_dir.name}/truth_imu.png", flush=True)


def gravity_model_figure(out_dir: Path) -> None:
    """How far the linear free-air model departs from the full WGS-84 formula."""
    h_km = np.linspace(0.0, 15.0, 301)
    micro_g = 9.80665e-6
    fig = go.Figure()
    for lat_deg, color in ((0, SIM), (45, SIM_2), (90, AQUA)):
        L_b = np.deg2rad(lat_deg)
        error = (normal_gravity(L_b, h_km * 1e3) - full_normal_gravity(L_b, h_km * 1e3)) / micro_g
        name = f"{lat_deg}° latitude"
        fig.add_trace(_line(h_km, error, name, color))
        fig.add_annotation(x=h_km[-1], y=error[-1], text=name, showarrow=False,
                           xanchor="left", xshift=8, font=dict(color="#52514e"))
    cruise_km = 15000 * 0.3048 / 1e3
    fig.add_vline(x=cruise_km, line=dict(color=GUIDE, dash="dot", width=1.5),
                  annotation_text="Packaged mission cruise, 15,000 ft",
                  annotation_position="top right")
    fig.add_hline(y=0.0, line=dict(color=GUIDE, width=1))
    fig.update_layout(title="Gravity error of the linear free-air model, against the full WGS-84 formula",
                      xaxis_title="Height above the ellipsoid (km)",
                      yaxis_title="Model minus WGS-84 formula (µg)",
                      **{**LAYOUT, "margin": dict(l=80, r=150, t=90, b=60)})
    _save(fig, out_dir, "gravity_model.png")


def round_trip_figure(out_dir: Path) -> None:
    """Navigator minus truth when the navigator is fed the truth's own IMU outputs."""
    rt = v.zero_noise_round_trip()
    keep = rt.error > 0.0                           # a log axis cannot show exact zeros
    fig = go.Figure([_line(rt.t[keep] / 60.0, rt.error[keep], "Position difference", SIM, width=1.5)])
    fig.update_yaxes(type="log", exponentformat="power", dtick=1)
    fig.update_layout(title="Zero-noise round trip on the packaged mission (τ<sub>i</sub> = 1 s)",
                      xaxis_title="Time (min)",
                      yaxis_title="Navigator minus truth (m)", showlegend=False, **LAYOUT)
    _save(fig, out_dir, "round_trip.png")


def patterns_figure(out_dir: Path) -> None:
    """The four waypoint patterns as flown, each reached from the south-west."""
    patterns = {
        "Orbit": "{type: orbit, turns: 1}",
        "Racetrack": "{type: racetrack, laps: 2, inbound_course_deg: 90, leg_time_min: 1.5}",
        "Figure-eight": "{type: figure_eight, loops: 1, axis_deg: 0}",
        "Raster": "{type: raster, lines: 4, line_length_nm: 4, line_spacing_m: 1500, track_deg: 90,"
                  " first_turn: left}",
    }
    fig = make_subplots(rows=2, cols=2, subplot_titles=list(patterns), vertical_spacing=0.14,
                        horizontal_spacing=0.08)
    R_N, R_E = wgs84_radii(np.radians(18.0))
    for n, pattern in enumerate(patterns.values()):
        row, col = n // 2 + 1, n % 2 + 1
        mission = mission_from_dict(read_mission_text(f"""format: 2
simulation_time: {{dt_s: 0.1}}
start:
  airborne: {{lat_deg: 17.95, lon_deg: -67.05, alt_ft: 5000, heading_deg: 45, speed_kt: 180}}
phases:
  - {{type: waypoint, lat_deg: 18.0, lon_deg: -67.0, alt_ft: 5000, pattern: {pattern}}}
"""))
        track = preview_track(mission, dt=0.5)
        east = (track.lambda_b - np.radians(-67.0)) * R_E * np.cos(np.radians(18.0)) / 1e3
        north = (track.L_b - np.radians(18.0)) * R_N / 1e3
        fix = start = len(track.t) - len(track.patterns[0].L_b)
        if n:
            # The join ends on the first return to the fix, or for the
            # racetrack abeam it, two turn radii to the right.
            abeam = -2.0 * (180 * 0.514444) ** 2 / (9.80665 * np.tan(np.radians(25.0))) / 1e3
            away = np.hypot(east[fix:], north[fix:] - (abeam if n == 1 else 0.0))
            left = int(np.argmax(away > 0.5))
            start = fix + left + int(np.argmax(away[left:] < 0.06))
        came = slice(max(fix - 60, 0), start + 1)
        fig.add_trace(_line(east[came], north[came], "Leg and join", GUIDE, width=2),
                      row=row, col=col)
        fig.add_trace(_line(east[start:], north[start:], "Pattern", SIM), row=row, col=col)
        fig.add_trace(go.Scatter(x=[0], y=[0], mode="markers", name="Fix",
                                 marker=dict(size=12, color="#52514e",
                                             line=dict(color="white", width=2))),
                      row=row, col=col)
        axis = "" if n == 0 else str(n + 1)
        seen_from = max(fix - 60, 0)
        fig.update_yaxes(scaleanchor=f"x{axis}", title_text="North (km)", row=row, col=col,
                         range=[north[seen_from:].min() - 0.5, north[seen_from:].max() + 0.5])
        fig.update_xaxes(title_text="East (km)", row=row, col=col,
                         range=[east[seen_from:].min() - 0.5, east[seen_from:].max() + 0.5])
    fig.update_traces(line_simplify=False, selector=dict(mode="lines"))
    fig.for_each_trace(lambda trace: trace.update(legendgroup=trace.name))
    seen = set()
    fig.for_each_trace(lambda trace: trace.update(
        showlegend=not (trace.name in seen or seen.add(trace.name))))
    fig.update_layout(title="The four waypoint patterns, as flown",
                      **{**LAYOUT, "margin": dict(l=80, r=30, t=140, b=60), "title_y": 0.97,
                         "legend": dict(orientation="h", yanchor="bottom", y=1.04, x=0.0)})
    fig.write_image(str(out_dir / "patterns.png"), **{**EXPORT, "width": 1200, "height": 1000})
    print(f"wrote {out_dir.name}/patterns.png", flush=True)


def landing_profile_figure(out_dir: Path) -> None:
    """The last part of a landing: gate, threshold, flare and touchdown."""
    truth = build_trajectory_from_config(read_mission_text("""format: 2
simulation_time: {dt_s: 0.1}
start:
  airborne: {lat_deg: 0.0, lon_deg: -0.2, alt_ft: 2000, heading_deg: 90, speed_kt: 160}
phases:
  - type: landing
    site: {lat_deg: 0.0, lon_deg: 0.0, elevation_ft: 0, heading_deg: 90}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 125}
""")).truth
    x = truth.lambda_b * WGS84_A                    # past the threshold, along the equator [m]
    gate, = truth.landings
    aim = 50 * 0.3048 / np.tan(np.radians(3.0))
    shown = (x > -1000.0) & (x < 700.0)
    path = np.array([-1000.0, aim])
    marks = [("Gate, at the 200 ft decision height", aim - gate.distance, gate.height, 60, -30),
             ("Threshold, crossed at 50 ft", 0.0, np.interp(0.0, x, truth.h_b), 60, -40),
             ("Aim point", aim, 0.0, -50, 45),
             ("Touchdown, at 400 m", 400.0, 0.0, 50, 45)]
    fig = go.Figure([_line(path, (aim - path) * np.tan(np.radians(3.0)), "Glide path", GUIDE,
                           dash="dash", width=2),
                     _line(x[shown], truth.h_b[shown], "Flown", SIM, width=3)])
    fig.update_traces(line_simplify=False)
    fig.add_trace(go.Scatter(x=[m[1] for m in marks], y=[m[2] for m in marks], mode="markers",
                             showlegend=False, marker=dict(size=11, color="#52514e",
                                                           line=dict(color="white", width=2))))
    for text, at, height, ax, ay in marks:
        fig.add_annotation(x=at, y=height, text=text, ax=ax, ay=ay, showarrow=True, arrowhead=0,
                           arrowcolor="#52514e", xanchor="left" if ax > 0 else "right",
                           font=dict(color="#52514e"))
    fig.update_layout(title="The end of a landing: glide path, flare and touchdown",
                      xaxis_title="Distance past the threshold (m)",
                      yaxis_title="Height above the runway (m)", yaxis_range=[-14, 75],
                      xaxis_range=[-1000, 700], **LAYOUT)
    _save(fig, out_dir, "landing_profile.png")


def build_all(out_dir: Path) -> None:
    """Draws every Theory-page figure into out_dir."""
    out_dir.mkdir(parents=True, exist_ok=True)
    truth_imu_figure(out_dir)
    gravity_model_figure(out_dir)
    round_trip_figure(out_dir)
    patterns_figure(out_dir)
    landing_profile_figure(out_dir)
