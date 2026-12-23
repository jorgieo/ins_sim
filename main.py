import argparse
import os
import sys
from datetime import datetime
from types import SimpleNamespace

import numpy as np
import matplotlib.pyplot as plt

from ins_sim.trajectory.kinematics import build_trajectory
from ins_sim.sensors.imu import IMUSpec, load_imu_spec
from ins_sim.navigation.strapdown import (PRECISION_WITHOUT_OVERSAMPLING, NavState,
                                          strapdown_navgrade)
from ins_sim.evaluation.covariance import error_budget
from ins_sim.evaluation.errors import position_error
from ins_sim.evaluation.monte_carlo import run_monte_carlo, percentile_envelope
from ins_sim.evaluation.visualization import build_summary_figure
from ins_sim.gui.figures import figure_map, landing_results
from ins_sim.gui.summary import percent
from ins_sim.config import default_trajectory_path, default_imu_spec_path

NM = 1852.0


def run_self_consistency_check(truth, tau_i, mechanization="basic"):
    """Runs a zero-noise strapdown integration to verify truth IMU self-consistency.

    Feeds the truth trajectory's own omega_ib^b and f_ib^b directly into
    strapdown_navgrade and compares the result against the truth
    position. For the default truth and the basic mechanization the two
    agree to rounding; for an oversampled truth the difference is the
    mechanization's own error. Pure function, no I/O.

    Args:
        truth: Truth trajectory exposing L_b, lambda_b, h_b, v_eb_n,
            C_b_n, omega_ib_b, f_ib_b and r_lb_l.
        tau_i: Integration interval [s].
        mechanization: "basic" or "precision". Defaults to "basic".

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: (zero_err, zero_r_lb_l) where
            zero_err is the 3D position error norm at each time step,
            shape (M,) [m], and zero_r_lb_l is the zero-noise strapdown
            position relative to the start point, shape (M, 3) [m].
    """
    init_state = NavState(truth.L_b[0], truth.lambda_b[0], truth.h_b[0],
                          truth.v_eb_n[0].copy(),
                          truth.C_b_n[0].as_quat()) # pyright: ignore[reportCallIssue]
    zero_r_lb_l = strapdown_navgrade(truth.omega_ib_b, truth.f_ib_b, init_state,
                                     tau_i, meas_h_b=truth.h_b,
                                     mechanization=mechanization).r_lb_l
    zero_err = np.linalg.norm(zero_r_lb_l - truth.r_lb_l, axis=1)
    return zero_err, zero_r_lb_l


def simulate(truth, spec: IMUSpec, n_trials: int, seed: int = 0,
             mechanization: str = "basic", n_workers: int | None = None):
    """Runs the noisy-IMU Monte Carlo ensemble and the 95th-pct error envelope.

    Truth-agnostic -- works with any duck-typed truth object
    (build_trajectory- or TruthTrajectory-built).

    Args:
        truth: Truth trajectory exposing t, tau_i, L_b, lambda_b, h_b,
            v_eb_n, C_b_n, omega_ib_b, f_ib_b and r_lb_l.
        spec: IMU error-parameter set.
        n_trials: Number of independent Monte Carlo trials.
        seed: Seed for the master random generator. Defaults to 0.
        mechanization: "basic" or "precision". Defaults to "basic".
        n_workers: Worker processes for the trials; None uses every CPU
            core. Defaults to None.

    Returns:
        tuple: (mc, r95), the MonteCarloResult and the 95th-percentile 3D
            position-error envelope, shape (M,) [m].
    """
    mc = run_monte_carlo(truth, spec, n_trials=n_trials, seed=seed,
                         mechanization=mechanization, n_workers=n_workers)
    delta_r_eb_n = position_error(mc.est_L_b, mc.est_lambda_b, mc.est_h_b,
                                  truth.L_b, truth.lambda_b, truth.h_b)
    r95 = percentile_envelope(delta_r_eb_n, q=95)
    return mc, r95


def print_trajectory_summary(truth):
    """Prints a one-line summary of trajectory length, duration, and sampling.

    Args:
        truth: Truth trajectory exposing r_lb_l, t, tau_i and g.

    Returns:
        None: Prints to stdout.
    """
    total_dist = np.sum(np.linalg.norm(np.diff(truth.r_lb_l, axis=0), axis=1))
    print(f"Total path  : {total_dist/NM:.1f} nm  ({total_dist/1e3:.0f} km)")
    print(f"Duration    : {truth.t[-1]/60:.1f} min  ({truth.t[-1]:.0f} s)")
    print(f"Samples     : {len(truth.t):,}  (dt={truth.tau_i} s)")
    print(f"Start g     : {truth.g[0]:.5f} m/s²")


def print_self_consistency_summary(truth, zero_err):
    """Prints the zero-noise self-consistency error at several time fractions.

    Args:
        truth: Truth trajectory exposing t, v_eb_n_dot and f_ib_b.
        zero_err: Zero-noise position error norm at each time step,
            shape (M,) [m], as returned by run_self_consistency_check.

    Returns:
        None: Prints to stdout.
    """
    print(f"Zero-noise error  start: {zero_err[0]:.3f} m  max: {zero_err.max():.1f} m  end: {zero_err[-1]:.1f} m")

    M_diag = len(truth.t)
    for pct in [10, 25, 50, 75, 100]:
        idx = int(pct/100 * (M_diag - 1))
        print(f"  t = {truth.t[idx]/60:.1f} min ({pct}%): err = {zero_err[idx]:.1f} m")

    print(f"Max |dv_eb_n/dt|: {np.linalg.norm(truth.v_eb_n_dot, axis=1).max():.2f} m/s² \n"
          f"Max |f_ib_b|: {np.linalg.norm(truth.f_ib_b, axis=1).max():.2f} m/s²")


def print_error_budget(budget, mc_cep_m: float) -> None:
    """Prints each error source's predicted CEP and share of the horizontal variance.

    Columns are the whole hours of flight, or the end of the flight when it
    is shorter than an hour.

    Args:
        budget: ErrorBudget from `ins_sim.evaluation.covariance.error_budget`.
        mc_cep_m: The Monte Carlo CEP at the end of the flight [m], printed
            beside the prediction.

    Returns:
        None: Prints to stdout.
    """
    t = budget.total.t
    marks = [h * 3600.0 for h in range(1, int(t[-1] // 3600.0) + 1)] or [t[-1]]
    cols = [int(np.argmin(np.abs(t - mark))) for mark in marks]
    horizontal = lambda part, k: part.var[k, 6] + part.var[k, 7]
    print("Error budget (covariance analysis): CEP with each source alone [NM], "
          "and its share of the horizontal variance")
    print(f"  {'':38s}" + "".join(f"{t[k] / 60:>14.0f} min" for k in cols))
    for name, part in budget.by_source.items():
        cells = "".join(
            f"{part.cep[k] / NM:>11.2f} ({100 * horizontal(part, k) / max(horizontal(budget.total, k), 1e-300):3.0f}%)"
            for k in cols)
        print(f"  {name:38s}{cells}")
    print(f"  {'All sources: predicted CEP':38s}"
          + "".join(f"{budget.total.cep[k] / NM:>18.2f}" for k in cols))
    print(f"Predicted CEP at the end: {budget.total.cep[-1] / NM:.2f} NM; "
          f"Monte Carlo: {mc_cep_m / NM:.2f} NM")


def print_landings(result) -> None:
    """Prints each landing's probability of success; nothing without landings.

    Args:
        result: The run, as `ins_sim.gui.figures.landing_results` takes it:
            the truth, the trials' arrays and the error budget.

    Returns:
        None: Prints to stdout.
    """
    landings = landing_results(result)
    if not landings:
        return
    print("Landings: P(success) at the decision height, from the trials (95% interval) "
          "and as predicted")
    encoding = sys.stdout.encoding or "utf-8"
    for name, trials, prediction in landings:
        # A label may hold characters the console can't print
        name = name.encode(encoding, "replace").decode(encoding)
        low, high = trials.interval
        predicted = "" if prediction is None else f", predicted {percent(prediction.probability)}"
        print(f"  {name:38s}{percent(trials.probability):>5s} "
              f"({percent(low)} to {percent(high)}){predicted}")


def parse_args(argv=None):
    """Parses the headless CLI arguments (defaults preserve legacy behavior).

    Args:
        argv: Argument list, or None for sys.argv.

    Returns:
        argparse.Namespace: config, imu_spec, trials, dt, seed,
            mechanization, oversample.
    """
    parser = argparse.ArgumentParser(
        description="Headless INS Monte Carlo run: summary figure + "
                    "interactive ground-track map.")
    parser.add_argument("--config", default=str(default_trajectory_path()),
                        help="Trajectory mission YAML "
                             "(default: packaged BQN departure)")
    parser.add_argument("--imu-spec", default=str(default_imu_spec_path()),
                        help="IMU error spec YAML "
                             "(default: packaged navigation-grade spec)")
    parser.add_argument("--trials", type=int, default=20,
                        help="Monte Carlo trial count (default 20)")
    parser.add_argument("--dt", type=float, default=0.1,
                        help="Integration time step [s] (default 0.1)")
    parser.add_argument("--seed", type=int, default=42,
                        help="Master RNG seed (default 42)")
    parser.add_argument("--mechanization", choices=("basic", "precision"),
                        default="basic",
                        help="Strapdown update: basic (first order) or "
                             "precision (coning and sculling corrections) "
                             "(default basic)")
    parser.add_argument("--oversample", type=int, default=None, metavar="M",
                        help="Build the truth M times per time step and "
                             "give the IMU outputs as averages over each "
                             "step, as an integrating IMU does (default: "
                             "off, outputs exact for the basic update)")
    return parser.parse_args(argv)


def main(argv=None):
    """Runs the end-to-end INS Monte Carlo simulation and renders its outputs.

    Builds the truth trajectory from the mission YAML, verifies truth
    IMU self-consistency, runs the noisy-IMU Monte Carlo ensemble, then
    renders the summary figure and saves an interactive ground-track
    map.

    Args:
        argv: CLI argument list, or None for sys.argv.

    Returns:
        None.
    """
    args = parse_args(argv)
    simulation_start = datetime.now()

    truth, v_sprint, R_turn = build_trajectory(args.config, tau_i=args.dt,
                                               oversample=args.oversample)
    print_trajectory_summary(truth)
    if args.mechanization == "precision" and args.oversample is None:
        print(f"Note: {PRECISION_WITHOUT_OVERSAMPLING}.")

    # Diagnostic: zero-noise strapdown verifies truth IMU self-consistency
    zero_err, _ = run_self_consistency_check(truth, truth.tau_i,
                                             mechanization=args.mechanization)
    print_self_consistency_summary(truth, zero_err)

    n_trials = args.trials
    spec = load_imu_spec(args.imu_spec)
    mc, r95 = simulate(truth, spec, n_trials=n_trials, seed=args.seed,
                       mechanization=args.mechanization)
    print(f"95th-pct error  start: {r95[0]:6.3f} m   end: {r95[-1]:6.1f} m")
    budget = error_budget(truth, spec, step_s=max(args.dt, 1.0))
    delta_r_eb_n = position_error(mc.est_L_b[:, -1], mc.est_lambda_b[:, -1], mc.est_h_b[:, -1],
                                  truth.L_b[-1], truth.lambda_b[-1], truth.h_b[-1])
    print_error_budget(budget, float(np.median(np.hypot(delta_r_eb_n[:, 0], delta_r_eb_n[:, 1]))))
    result = SimpleNamespace(truth=truth, **mc._asdict(), n_trials=n_trials, budget=budget)
    print_landings(result)

    elapsed = datetime.now() - simulation_start
    hours, rem = divmod(elapsed.total_seconds(), 3600)
    minutes, seconds = divmod(rem, 60)
    print(f"Monte Carlo simulation time: {int(hours)}h {int(minutes)}m {int(seconds)}s")

    fig  = build_summary_figure(truth, mc, r95)
    fmap = figure_map(result)

    maps_dir = os.path.join(os.path.dirname(__file__), "maps")
    os.makedirs(maps_dir, exist_ok=True)
    map_path = os.path.join(maps_dir, "trajectory_map.html")
    fmap.write_html(map_path, include_plotlyjs=True,
                    config={"scrollZoom": True})
    print(f"Interactive map saved: {map_path}")

    plt.show()


if __name__ == "__main__":
    main()
