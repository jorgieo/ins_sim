"""Plotly figure builders for the simulator's visualization tabs.

Qt-free by design: every builder takes a SimulationResult-shaped object
(truth, est_r_lb_l, est_euler_nb, est_L_b, est_lambda_b, est_v_eb_n,
est_h_b, delta_psi_nb_n, r95, n_trials, and optionally budget, the
covariance analysis's ErrorBudget) and returns a
plotly.graph_objects.Figure, so the module is
unit-testable headlessly and reusable from the CLI (main.py's saved map).

Chart language matches the rest of the project: navy = truth/mean,
steelblue = individual trials, crimson = uncertainty bounds (dashed
crimson: the covariance analysis's prediction), darkorange = fits. On the
Landings tab navy is the limits, and a trial's marker its outcome. The
Error Budget tab uses the fixed categorical order in SOURCE_COLORS.

All Monte Carlo trials are always drawn. To keep figures responsive at
high trial counts, the N trial polylines of a figure are emitted as ONE
trace with NaN separators (single legend entry, no per-trial trace
overhead), and time is downsampled adaptively so a figure's trial
payload stays under ~MAX_TRIAL_POINTS points.
"""

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from ins_sim.evaluation.covariance import ERROR_SOURCES
from ins_sim.evaluation.errors import position_error, velocity_error
from ins_sim.evaluation.landing import landing_assessment, landing_prediction
from ins_sim.evaluation.monte_carlo import tube_envelopes, tube_rings

NM = 1852.0

NAVY = "navy"
STEELBLUE_FAINT = "rgba(70, 130, 180, 0.30)"
CRIMSON_BAND = "rgba(220, 20, 60, 0.25)"
CRIMSON = "crimson"
#: One color per error source of the budget, in ERROR_SOURCES order.
SOURCE_COLORS = ("#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4",
                 "#008300", "#6250d6")
ORANGE = "darkorange"

#: Max points across all trials in one figure's trial-bundle trace.
MAX_TRIAL_POINTS = 500_000
#: Max points for single-line traces (truth tracks, envelopes).
MAX_LINE_POINTS = 4000
#: Rings along the 3D error tube's length.
MAX_TUBE_RINGS = 600
#: Legend name of the 3D error tube.
TUBE_NAME = "95th-pct error (horizontal × vertical)"

LAYOUT_KW = dict(template="plotly_white", margin=dict(l=60, r=20, t=50, b=50))


def _line_step(M: int) -> int:
    return max(1, M // MAX_LINE_POINTS)


def _trial_step(n_trials: int, M: int) -> int:
    return max(1, (n_trials * M) // MAX_TRIAL_POINTS)


def _nan_join(rows):
    """Concatenates the rows of a 2D array with NaN separators.

    Plotly draws NaN as a line break, so N polylines can ship as one
    trace (single legend entry, no per-trial trace overhead).

    Args:
        rows: Per-trial values, shape (N, K).

    Returns:
        numpy.ndarray: Flat array of shape (N*(K+1),).
    """
    N, K = rows.shape
    joined = np.full((N, K + 1), np.nan)
    joined[:, :K] = rows
    return joined.ravel()


def _bundle(x, ys):
    """NaN-separated (x, y) arrays for N polylines sharing one x axis.

    Args:
        x: Shared x values, shape (K,).
        ys: Per-trial y values, shape (N, K).

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (xb, yb), each shape
            (N*(K+1),).
    """
    return np.tile(np.append(x, np.nan), len(ys)), _nan_join(ys)


def position_errors(result) -> np.ndarray:
    """Per-run position error delta_r_eb^n in local NED [m], shape (n_trials, M, 3)."""
    truth = result.truth
    return position_error(result.est_L_b, result.est_lambda_b, result.est_h_b,
                          truth.L_b, truth.lambda_b, truth.h_b)


def horizontal_error_nm(result, delta_r_eb_n=None) -> np.ndarray:
    """Per-run horizontal position error in NM, shape (n_trials, M).

    Args:
        result: The SimulationResult.
        delta_r_eb_n: Its position errors, if already computed (see
            `position_errors`).
    """
    if delta_r_eb_n is None:
        delta_r_eb_n = position_errors(result)
    return np.linalg.norm(delta_r_eb_n[:, :, :2], axis=2) / NM


# =========================================================================
# CEP
# =========================================================================

def cep_fit(t_hr, horiz_err_nm):
    """The ensemble CEP over time, and its linear drift fit over the first hour.

    The CEP is the pointwise 50th percentile of the runs' horizontal error.
    The CEP plot draws the fit, and the summary cards show its slope.

    Args:
        t_hr: Sample times [h], shape (M,).
        horiz_err_nm: The runs' horizontal errors [NM], shape (n_trials, M).

    Returns:
        tuple: The CEP [NM], shape (M,), and the fit's ``(slope [NM/h],
            intercept [NM])``, or None when the first hour has fewer than
            two samples.
    """
    # --8<-- [start:cep]
    cep = np.percentile(horiz_err_nm, 50, axis=0)
    mask = t_hr <= 1.0
    coeffs = np.polyfit(t_hr[mask], cep[mask], 1) if mask.sum() >= 2 else None
    # --8<-- [end:cep]
    return cep, coeffs


def figure_cep(result, horiz_err_nm=None) -> go.Figure:
    """Every run's horizontal error [NM] vs decimal hours, + CEP drift fit.

    The runs are drawn with WebGL (Scattergl): there can be 500k points.
    The fit and the predicted CEP are WebGL too: plotly draws WebGL
    traces above SVG ones, so SVG lines would hide under the runs.
    Pass ``horiz_err_nm`` (from `horizontal_error_nm`) to reuse it.
    """
    truth = result.truth
    t_hr = truth.t / 3600.0
    if horiz_err_nm is None:
        horiz_err_nm = horizontal_error_nm(result)

    fig = go.Figure()

    s = _trial_step(result.n_trials, len(t_hr))
    xb, yb = _bundle(t_hr[::s], horiz_err_nm[:, ::s])
    fig.add_trace(go.Scattergl(
        x=xb, y=yb, mode="lines",
        line=dict(color=STEELBLUE_FAINT, width=1),
        name="Individual runs",
        hovertemplate="t = %{x:.2f} hr<br>error = %{y:.2f} NM<extra></extra>",
    ))

    _, coeffs = cep_fit(t_hr, horiz_err_nm)
    if coeffs is not None:
        x_fit = np.array([t_hr[0], t_hr[-1]])
        fig.add_trace(go.Scattergl(
            x=x_fit, y=np.polyval(coeffs, x_fit), mode="lines",
            line=dict(color=ORANGE, width=2, dash="dash"),
            name=f"CEP linear fit  {coeffs[0]:.2f} NM/hr",
            hoverinfo="skip",
        ))
        fig.add_vline(x=1.0, line_color="gray", line_width=1, line_dash="dot")

    budget = getattr(result, "budget", None)
    if budget is not None:
        cov = budget.total
        s = _line_step(len(cov.t))
        fig.add_trace(go.Scattergl(
            x=cov.t[::s] / 3600.0, y=cov.cep[::s] / NM, mode="lines",
            line=dict(color=CRIMSON, width=2, dash="dash"),
            name="Predicted CEP (covariance)",
            hovertemplate="t = %{x:.2f} hr<br>predicted CEP = %{y:.2f} NM<extra></extra>",
        ))

    fig.update_layout(
        title=f"Horizontal position error — {result.n_trials} runs",
        xaxis_title="Time (hr)", yaxis_title="Horizontal error (NM)",
        **LAYOUT_KW)
    return fig


# =========================================================================
# ±3σ band figures (attitude / velocity / position)
# =========================================================================

def _bands_figure(t_min, err_runs, panels, unit: str,
                  predicted=None) -> go.Figure:
    """Three stacked panels of mean error with ±3σ bands.

    Args:
        t_min: Time axis [min], shape (M,).
        err_runs: Per-trial error, shape (n_trials, M, 3).
        panels: list of (column index, panel title) per subplot row.
        unit: Y-axis unit label.
        predicted: Optional (t_min, sigma) from the covariance analysis,
            sigma shape (K, 3) in the same unit; drawn as dashed ±3σ lines.

    Returns:
        plotly.graph_objects.Figure: The assembled subplot figure.
    """
    # --8<-- [start:bands]
    mean = err_runs.mean(axis=0)
    # Unbiased (N−1) spread; a single trial has no spread to estimate.
    sigma = err_runs.std(axis=0, ddof=1 if len(err_runs) > 1 else 0)
    # --8<-- [end:bands]
    s = _line_step(len(t_min))
    t = t_min[::s]

    fig = make_subplots(rows=len(panels), cols=1, shared_xaxes=True,
                        subplot_titles=[title for _, title in panels],
                        vertical_spacing=0.08)
    for row, (col, title) in enumerate(panels, start=1):
        lo = (mean[:, col] - 3 * sigma[:, col])[::s]
        hi = (mean[:, col] + 3 * sigma[:, col])[::s]
        fig.add_trace(go.Scatter(
            x=t, y=hi, mode="lines", line=dict(width=0),
            hoverinfo="skip", showlegend=False), row=row, col=1)
        fig.add_trace(go.Scatter(
            x=t, y=lo, mode="lines", line=dict(width=0),
            fill="tonexty", fillcolor=CRIMSON_BAND,
            name="±3σ", legendgroup="band", showlegend=(row == 1),
            hoverinfo="skip"), row=row, col=1)
        fig.add_trace(go.Scatter(
            x=t, y=mean[::s, col], mode="lines",
            line=dict(color=NAVY, width=1.5),
            name="Mean error", legendgroup="mean", showlegend=(row == 1),
            hovertemplate=("t = %{x:.1f} min<br>"
                           f"{title} = %{{y:.3g}} {unit}<extra></extra>"),
        ), row=row, col=1)
        if predicted is not None:
            t_cov, sigma_cov = predicted
            sc = _line_step(len(t_cov))
            for sign in (1, -1):
                fig.add_trace(go.Scatter(
                    x=t_cov[::sc], y=sign * 3 * sigma_cov[::sc, col], mode="lines",
                    line=dict(color=CRIMSON, width=1.5, dash="dash"),
                    name="Predicted ±3σ (covariance)", legendgroup="predicted",
                    showlegend=bool(row == 1 and sign == 1),
                    hovertemplate=("t = %{x:.1f} min<br>"
                                   f"predicted 3σ = %{{y:.3g}} {unit}<extra></extra>"),
                ), row=row, col=1)
        fig.add_hline(y=0.0, line_color="gray", line_width=1,
                      line_dash="dot", row=row, col=1)
        fig.update_yaxes(title_text=f"{title} ({unit})", row=row, col=1)
    fig.update_xaxes(title_text="Time (min)", row=len(panels), col=1)
    fig.update_layout(**LAYOUT_KW)
    return fig


def _predicted(result, name: str, to_unit: float = 1.0):
    """(t [min], sigma) of one error from the covariance analysis, or None."""
    budget = getattr(result, "budget", None)
    if budget is None:
        return None
    return budget.total.t / 60.0, getattr(budget.total, name) * to_unit


def figure_attitude(result) -> go.Figure:
    """Attitude error delta_psi_nb^n (tilts and heading) with ±3σ bands [deg]."""
    return _bands_figure(
        result.truth.t / 60.0, np.rad2deg(result.delta_psi_nb_n),
        [(0, "North tilt error"), (1, "East tilt error"),
         (2, "Heading error")],
        "deg", _predicted(result, "sigma_delta_psi_nb_n", 180.0 / np.pi))


def figure_velocity(result) -> go.Figure:
    """NED velocity errors with ±3σ bands [m/s]."""
    truth = result.truth
    return _bands_figure(
        truth.t / 60.0, velocity_error(result.est_v_eb_n, truth.v_eb_n),
        [(0, "North velocity error"), (1, "East velocity error"),
         (2, "Down velocity error")],
        "m/s", _predicted(result, "sigma_delta_v_eb_n"))


def figure_position(result, delta_r_eb_n=None) -> go.Figure:
    """NED position errors with ±3σ bands [m].

    Pass ``delta_r_eb_n`` (from `position_errors`) to reuse it.
    """
    truth = result.truth
    if delta_r_eb_n is None:
        delta_r_eb_n = position_errors(result)
    return _bands_figure(
        truth.t / 60.0, delta_r_eb_n,
        [(0, "North position error"), (1, "East position error"),
         (2, "Down position error")],
        "m", _predicted(result, "sigma_delta_r_eb_n"))


# =========================================================================
# Error budget
# =========================================================================

def horizontal_shares(budget) -> np.ndarray:
    """Each source's share of the predicted horizontal position variance [%].

    Returns:
        numpy.ndarray: Shares in ERROR_SOURCES order, shape (n_sources, K);
            zero where the total is zero.
    """
    total = budget.total.var[:, 6] + budget.total.var[:, 7]
    parts = np.array([budget.by_source[name].var[:, 6] + budget.by_source[name].var[:, 7]
                      for name in ERROR_SOURCES])
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.where(total > 0, 100.0 * parts / np.where(total > 0, total, 1.0), 0.0)


def figure_error_budget(result, shares=None) -> go.Figure:
    """Each error source's share of the predicted horizontal position variance over time.

    The covariance analysis is linear, so the sources' variances add up to
    the total; the stacked areas always fill 100%. Pass ``shares`` (from
    `horizontal_shares`) to reuse them.
    """
    budget = result.budget
    t_min = budget.total.t / 60.0
    s = _line_step(len(t_min))
    if shares is None:
        shares = horizontal_shares(budget)
    fig = go.Figure()
    for name, color, share in zip(ERROR_SOURCES, SOURCE_COLORS, shares):
        fig.add_trace(go.Scatter(
            x=t_min[::s], y=share[::s], mode="lines", stackgroup="share",
            line=dict(color=color, width=0.5), fillcolor=color, name=name,
            hovertemplate=f"{name}: %{{y:.1f}}%<extra></extra>",
        ))
    fig.update_layout(
        title="Share of the predicted horizontal position variance, by error source",
        xaxis_title="Time (min)", yaxis_title="Share of variance (%)",
        yaxis=dict(range=[0, 100]), hovermode="x unified", **LAYOUT_KW)
    return fig


# =========================================================================
# Landings
# =========================================================================

#: Widest half-width of a landing's 95% ellipse worth drawing, in either angle [rad].
#: Beyond it the position error rivals the distance to the aim point, and
#: the angles no longer follow the first-order prediction.
_MAX_ELLIPSE_ANGLE = np.pi / 2


def landing_results(result) -> list[tuple]:
    """Each landing's name, how the trials fare at it, and its prediction.

    The cards, the Landings tab, the export and main.py all report these.

    Args:
        result: A SimulationResult (or an object shaped like one).

    Returns:
        list[tuple]: One ``(name, LandingSuccess, LandingPrediction)`` per
            landing, in the order flown; empty when the mission has none.
            The name is the landing's label, or its number, such as
            "Landing 2". The prediction is None without a budget.
    """
    if not getattr(result.truth, "landings", ()):
        return []
    trials = landing_assessment(result.truth, result)
    budget = getattr(result, "budget", None)
    predicted = ([None] * len(trials) if budget is None
                 else landing_prediction(result.truth, budget.total))
    return [(landing.gate.label or f"Landing {number}", landing, prediction)
            for number, (landing, prediction)
            in enumerate(zip(trials, predicted, strict=True), start=1)]


def _ellipse_95(cov, n=181):
    """The outline of the 95% ellipse of a 2-D Gaussian about zero, shape (2, n)."""
    variances, axes = np.linalg.eigh(cov)
    angle = np.linspace(0.0, 2.0 * np.pi, n)
    radius = np.sqrt(-2.0 * np.log(0.05))           # of a unit Gaussian
    return axes * (radius * np.sqrt(np.maximum(variances, 0.0))) @ [np.cos(angle), np.sin(angle)]


def _padded(*values):
    """An axis range holding zero and all the values, with a margin. NaN is ignored."""
    values = np.concatenate([[0.0], *values])
    low, high = np.nanmin(values), np.nanmax(values)
    margin = 0.06 * (high - low)
    return [low - margin, high + margin]


def figure_landings(result) -> go.Figure:
    """Each trial's azimuth and elevation errors at the decision height [deg].

    One panel per landing, with the limits as a box and the covariance
    analysis's 95% ellipse when the result has a budget. A panel whose
    ellipse would be too wide to mean anything says so instead.
    """
    landings = landing_results(result)
    n_cols = int(np.ceil(np.sqrt(len(landings))))
    n_rows = -(-len(landings) // n_cols)
    # Labels are the user's text, and plotly reads <tags> in titles
    fig = make_subplots(
        rows=n_rows, cols=n_cols, vertical_spacing=0.3 / n_rows, horizontal_spacing=0.2 / n_cols,
        subplot_titles=[f"{name.replace('&', '&amp;').replace('<', '&lt;')}: "
                        f"{np.count_nonzero(landing.success)} of "
                        f"{len(landing.success)} trials within the limits"
                        for name, landing, _ in landings])

    for i, (_, landing, prediction) in enumerate(landings):
        at = dict(row=i // n_cols + 1, col=i % n_cols + 1)
        first = i == 0
        azimuth, elevation = np.rad2deg(landing.azimuth), np.rad2deg(landing.elevation)
        for within, name, symbol in ((True, "Trial within the limits", "circle"),
                                     (False, "Trial outside the limits", "circle-open")):
            which = np.flatnonzero(landing.success == within)
            fig.add_trace(go.Scatter(
                x=azimuth[which], y=elevation[which], mode="markers", customdata=which + 1,
                marker=dict(color="steelblue", size=8, symbol=symbol, opacity=0.8),
                name=name, legendgroup=name, showlegend=first,
                hovertemplate=("Trial %{customdata}<br>azimuth %{x:.2f}°<br>"
                               "elevation %{y:.2f}°<extra></extra>")), **at)

        ellipse = np.full((2, 1), np.nan)                    # drawn as nothing
        if prediction is not None:
            outline = np.rad2deg(_ellipse_95(prediction.cov_angles))
            if np.max(outline) <= np.rad2deg(_MAX_ELLIPSE_ANGLE):
                ellipse = outline
            else:
                fig.layout.annotations[i].text += (
                    "<br><sup>The predicted errors are too large for an ellipse</sup>")
            fig.add_trace(go.Scatter(
                x=ellipse[0], y=ellipse[1], mode="lines",
                line=dict(color=CRIMSON, width=2, dash="dash"), hoverinfo="skip",
                name="Predicted 95% (covariance)", legendgroup="predicted",
                showlegend=first), **at)

        az, el = np.rad2deg([landing.gate.azimuth_limit, landing.gate.elevation_limit])
        fig.add_trace(go.Scatter(
            x=[-az, az, az, -az, -az], y=[-el, -el, el, el, -el], mode="lines",
            line=dict(color=NAVY, width=2), name="Limits", legendgroup="limits",
            showlegend=first, hoverinfo="skip"), **at)

        # After the traces: plotly adds no line to an empty panel
        zero = dict(line_color="gray", line_width=1, line_dash="dot", layer="below")
        fig.add_hline(y=0.0, **zero, **at)
        fig.add_vline(x=0.0, **zero, **at)
        fig.update_xaxes(title_text="Azimuth error (deg, right +)", zeroline=False,
                         range=_padded(azimuth, ellipse[0], [-az, az]), **at)
        fig.update_yaxes(title_text="Elevation error (deg, high +)", zeroline=False,
                         range=_padded(elevation, ellipse[1], [-el, el]), **at)
    fig.update_layout(**{**LAYOUT_KW, "margin": dict(l=60, r=20, t=70, b=50)})
    return fig


# =========================================================================
# 3D trajectory
# =========================================================================

def _tube_mesh(r_lb_l, half_width, half_height, n_circle=24) -> go.Mesh3d:
    """Builds the swept 95th-pct error tube as a crimson mesh.

    Each cross-section is an ellipse (see
    `ins_sim.evaluation.monte_carlo.tube_rings`): ``half_width`` across
    the track horizontally, ``half_height`` vertically.

    Args:
        r_lb_l: Truth position relative to the start point (consistently
            scaled), shape (M, 3).
        half_width: Horizontal envelope per sample, shape (M,), same units.
        half_height: Vertical envelope per sample, shape (M,), same units.
        n_circle: Points per cross-section. Defaults to 24.

    Returns:
        plotly.graph_objects.Mesh3d: Tube mesh in (East, North, Up) axes.
    """
    M = len(r_lb_l)
    verts = tube_rings(r_lb_l, half_width, half_height, n_circle).reshape(M * n_circle, 3)

    # Two triangles per quad between ring k and k+1, wrapping the circle.
    k_idx = np.repeat(np.arange(M - 1), n_circle)
    j_idx = np.tile(np.arange(n_circle), M - 1)
    j_next = (j_idx + 1) % n_circle
    a = k_idx * n_circle + j_idx
    b = k_idx * n_circle + j_next
    cc = (k_idx + 1) * n_circle + j_idx
    d = (k_idx + 1) * n_circle + j_next
    tri_i = np.concatenate([a, b])
    tri_j = np.concatenate([b, d])
    tri_k = np.concatenate([cc, cc])

    return go.Mesh3d(
        x=verts[:, 1], y=verts[:, 0], z=-verts[:, 2],   # East, North, Up
        i=tri_i, j=tri_j, k=tri_k,
        color="crimson", opacity=0.25, name=TUBE_NAME,
        showlegend=True, hoverinfo="skip")


def figure_trajectory_3d(result, delta_r_eb_n=None) -> go.Figure:
    """3D track: truth vs all INS trials, with the 95th-pct error tube.

    The tube is as wide as the 95th-pct horizontal error and as tall as
    the 95th-pct vertical error. Pass ``delta_r_eb_n`` (from
    `position_errors`) to reuse it.
    """
    truth = result.truth
    if delta_r_eb_n is None:
        delta_r_eb_n = position_errors(result)
    P_km = truth.r_lb_l / 1000.0
    M = len(P_km)

    fig = go.Figure()

    s_t = _trial_step(result.n_trials, M)
    runs_km = result.est_r_lb_l[:, ::s_t] / 1000.0
    fig.add_trace(go.Scatter3d(
        x=_nan_join(runs_km[:, :, 1]), y=_nan_join(runs_km[:, :, 0]),
        z=_nan_join(-runs_km[:, :, 2]), mode="lines",
        line=dict(color=STEELBLUE_FAINT, width=1.5),
        name="INS estimates", hoverinfo="skip"))

    s = _line_step(M)
    fig.add_trace(go.Scatter3d(
        x=P_km[::s, 1], y=P_km[::s, 0], z=-P_km[::s, 2], mode="lines",
        line=dict(color="black", width=3), name="Truth",
        hovertemplate=("E = %{x:.1f} km<br>N = %{y:.1f} km<br>"
                       "Up = %{z:.2f} km<extra></extra>")))

    s_tube = max(1, M // MAX_TUBE_RINGS)
    half_width, half_height = tube_envelopes(delta_r_eb_n[:, ::s_tube])
    fig.add_trace(_tube_mesh(P_km[::s_tube], half_width / 1000.0, half_height / 1000.0))

    fig.update_layout(
        title=f"{result.n_trials}-trial Monte Carlo",
        scene=dict(xaxis_title="East (km)", yaxis_title="North (km)",
                   zaxis_title="Up (km)"),
        legend=dict(x=0.01, y=0.99),
        template="plotly_white", margin=dict(l=0, r=0, t=50, b=0))
    return fig


# =========================================================================
# Ground-track map
# =========================================================================

def figure_map(result, horiz_err_nm=None) -> go.Figure:
    """Interactive ground-track map: all trials, 95th-pct envelope, truth.

    MapLibre-based Scattermap on OpenStreetMap raster tiles (needs
    network for the basemap; overlays render regardless). Pass
    ``horiz_err_nm`` (from `horizontal_error_nm`) to reuse it.
    """
    truth = result.truth
    P = truth.r_lb_l
    M = len(P)
    lat_deg = np.rad2deg(truth.L_b)
    lon_deg = np.rad2deg(truth.lambda_b)
    t_min = truth.t / 60.0

    if horiz_err_nm is None:
        horiz_err_nm = horizontal_error_nm(result)
    horiz_err = horiz_err_nm * NM
    p95_horiz = np.percentile(horiz_err, 95, axis=0)

    # Perpendicular envelope in geographic space: track gradient ->
    # unit normal in metres -> offset by the 95th-pct horizontal error
    # -> back to degrees.
    dlat_m = np.gradient(lat_deg) * 111320.0
    dlon_m = np.gradient(lon_deg) * 111320.0 * np.cos(np.deg2rad(lat_deg))
    seg_len = np.hypot(dlat_m, dlon_m) + 1e-6
    perp_lat = -dlon_m / seg_len
    perp_lon = dlat_m / seg_len

    dlat = p95_horiz * perp_lat / 111320.0
    dlon = p95_horiz * perp_lon / (111320.0 * np.cos(np.deg2rad(lat_deg)))

    fig = go.Figure()

    s_t = _trial_step(result.n_trials, M)
    fig.add_trace(go.Scattermap(
        lat=_nan_join(np.rad2deg(result.est_L_b[:, ::s_t])),
        lon=_nan_join(np.rad2deg(result.est_lambda_b[:, ::s_t])),
        mode="lines",
        line=dict(color=STEELBLUE_FAINT, width=1),
        name="Trial tracks", hoverinfo="skip"))

    s = _line_step(M)
    env_lat = np.concatenate([(lat_deg + dlat)[::s], (lat_deg - dlat)[::-s]])
    env_lon = np.concatenate([(lon_deg + dlon)[::s], (lon_deg - dlon)[::-s]])
    fig.add_trace(go.Scattermap(
        lat=env_lat, lon=env_lon, mode="lines", fill="toself",
        fillcolor=CRIMSON_BAND, line=dict(color="crimson", width=1),
        name="95th-pct envelope", hoverinfo="skip"))

    customdata = np.column_stack(
        [t_min[::s], p95_horiz[::s], p95_horiz[::s] / NM])
    hover = ("t = %{customdata[0]:.1f} min<br>"
             "95th-pct error: %{customdata[1]:.0f} m "
             "(%{customdata[2]:.2f} NM)<extra></extra>")
    fig.add_trace(go.Scattermap(
        lat=lat_deg[::s], lon=lon_deg[::s], mode="lines",
        line=dict(color=NAVY, width=2), name="Truth track",
        customdata=customdata, hovertemplate=hover))

    # 5-minute tick markers along the truth track (same hover payload)
    idx = np.searchsorted(t_min, np.arange(0.0, t_min[-1], 5.0))
    fig.add_trace(go.Scattermap(
        lat=lat_deg[idx], lon=lon_deg[idx], mode="markers",
        marker=dict(size=9, color="white"),
        name="5-min markers",
        customdata=np.column_stack(
            [t_min[idx], p95_horiz[idx], p95_horiz[idx] / NM]),
        hovertemplate=hover))

    mid = M // 2
    fig.update_layout(
        map=dict(style="open-street-map",
                 center=dict(lat=float(lat_deg[mid]),
                             lon=float(lon_deg[mid])),
                 zoom=8),
        legend=dict(x=0.01, y=0.99, bgcolor="rgba(255,255,255,0.8)"),
        margin=dict(l=0, r=0, t=0, b=0))
    return fig
