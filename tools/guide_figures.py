"""Figures for the documentation's User guide that are not screenshots of the app.

Draws the example sortie of the "Writing a mission" page into
docs/assets/plots/. Called by

    python tools/generate_doc_plots.py --guide

or on its own, which needs neither the app nor a display:

    python tools/guide_figures.py

Chart conventions follow validation_figures.py.
"""

import sys
from pathlib import Path

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

from validation_figures import EXPORT, LAYOUT, SIM, _line  # noqa: E402
from ins_sim.config.checks import read_mission  # noqa: E402
from ins_sim.config.mission import mission_from_dict  # noqa: E402
from ins_sim.trajectory.preview import preview_track  # noqa: E402

PLOTS_DIR = REPO_ROOT / "docs" / "assets" / "plots"
SORTIE = REPO_ROOT / "docs" / "examples" / "missions" / "training_sortie.yaml"
INK = "#52514e"


def training_sortie_figure(out_dir: Path) -> None:
    """The example sortie's ground track from above, and its altitude."""
    track = preview_track(mission_from_dict(read_mission(SORTIE)), tau_i=0.1)
    lat, lon = np.rad2deg(track.L_b), np.rad2deg(track.lambda_b)
    t_min, alt_ft = track.t / 60.0, track.h_b / 0.3048

    fig = make_subplots(rows=2, cols=1, row_heights=[0.74, 0.26], vertical_spacing=0.12)
    fig.add_trace(_line(lon, lat, "Track", SIM), row=1, col=1)
    fig.add_trace(_line(t_min, alt_ft, "Altitude", SIM), row=2, col=1)

    # Every point: Plotly otherwise thins a line, which squares off the turns.
    fig.update_traces(line_simplify=False)

    # The start and each fix, then the parts of the flight in the altitude panel.
    survey, hold = track.patterns
    points = [("Runway 08: start and landing", lon[0], lat[0]),
              ("Survey box", np.rad2deg(survey.lambda_b[0]), np.rad2deg(survey.L_b[0])),
              ("Hold", np.rad2deg(hold.lambda_b[0]), np.rad2deg(hold.L_b[0]))]
    fig.add_trace(go.Scatter(
        x=[p[1] for p in points], y=[p[2] for p in points], mode="markers",
        marker=dict(size=11, color=INK, line=dict(color="white", width=2))), row=1, col=1)
    for (text, x, y), (ax, ay, anchor) in zip(
            points, [(20, 34, "left"), (24, 34, "left"), (0, -30, "center")]):
        fig.add_annotation(x=x, y=y, text=text, ax=ax, ay=ay, xanchor=anchor, showarrow=True,
                           arrowcolor=INK, arrowwidth=1, arrowhead=0, font=dict(color=INK),
                           row=1, col=1)
    start = [t_min[k] for k in track.phase_start]
    for text, a, b in (("Climb, survey", start[0], start[4]), ("Descent, hold", start[4], start[5]),
                       ("Approach", start[5], t_min[-1])):
        fig.add_annotation(x=(a + b) / 2, y=7400, text=text, showarrow=False,
                           font=dict(color=INK), row=2, col=1)
    for t in (start[4], start[5]):
        fig.add_vline(x=t, line=dict(color="#8f8d87", dash="dot", width=1.5), row=2, col=1)

    fig.update_yaxes(title_text="Latitude (°)", scaleanchor="x",
                     scaleratio=1.0 / np.cos(np.mean(track.L_b)), row=1, col=1)
    fig.update_xaxes(title_text="Longitude (°)", constrain="domain",
                     range=[lon.min() - 0.03, lon.max() + 0.03], row=1, col=1)
    fig.update_yaxes(title_text="Altitude (ft)", range=[0, 8400], row=2, col=1)
    fig.update_xaxes(title_text="Time (min)", range=[0, t_min[-1]], row=2, col=1)
    fig.update_layout(title="The training sortie, from above and in altitude", showlegend=False,
                      **{**LAYOUT, "margin": dict(l=80, r=30, t=70, b=60)})
    fig.write_image(str(out_dir / "training_sortie.png"), **{**EXPORT, "width": 1200, "height": 1050})
    print(f"wrote {out_dir.name}/training_sortie.png", flush=True)


def build_all(out_dir: Path) -> None:
    """Draws every User guide figure into out_dir."""
    out_dir.mkdir(parents=True, exist_ok=True)
    training_sortie_figure(out_dir)


if __name__ == "__main__":
    build_all(PLOTS_DIR)
