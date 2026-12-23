"""Saving a run's results to a folder.

Qt-free, like ins_sim.gui.pages, so the window can run it in a background
thread and the tests can run without Qt. `export_run` writes into a new
subfolder of the chosen folder:

- ``results.npz``: every per-trial array, the truth and the error budget;
- ``summary.csv``: the table under the CEP tab, one row per hour;
- ``budget.csv``: the table under the Error Budget tab, one row per time;
- ``landings.csv``: each landing's probability of success, one row per
  landing, when the mission has any;
- ``config.json``: the run's settings, seed, trials completed and the
  ins_sim version;
- ``plots/``: the HTML pages, with ``plotly.min.js`` beside the folder.
"""

import csv
import json
import shutil
from datetime import datetime
from importlib import metadata
from pathlib import Path

import numpy as np

from ins_sim.gui import figures
from ins_sim.gui.pages import PLOTLY_JS, Table, budget_table, cep_table, write_pages

#: The per-trial arrays of a result, saved under their own names.
TRIAL_ARRAYS = ("est_r_lb_l", "est_euler_nb", "est_L_b", "est_lambda_b",
                "est_v_eb_n", "est_h_b", "delta_psi_nb_n")
#: The truth arrays, saved as ``truth_<name>``.
TRUTH_ARRAYS = ("t", "r_lb_l", "v_eb_n", "L_b", "lambda_b", "h_b", "euler_nb",
                "omega_ib_b", "f_ib_b", "g")


def export_run(result, folder: str | Path, now: datetime | None = None) -> Path:
    """Writes a run's results into a new subfolder of ``folder``.

    Args:
        result: A SimulationResult (or an object shaped like one).
        folder: An existing folder to export into.
        now: The export time, for the subfolder's name and config.json.
            Defaults to the current time.

    Returns:
        pathlib.Path: The new subfolder, named after the mission and the
            time, such as ``bqn_departure_2026-12-03_141502``.
    """
    now = now or datetime.now()
    out = _new_folder(Path(folder), result, now)
    save_arrays(result, out / "results.npz")
    _write_table(out / "summary.csv", "hour", _summary(result))
    budget = getattr(result, "budget", None)
    if budget is not None:
        _write_table(out / "budget.csv", "time",
                     budget_table(budget, figures.horizontal_shares(budget)))
    if landings := figures.landing_results(result):
        _write_landings(out / "landings.csv", landings)
    _write_config(out / "config.json", result, now)
    _copy_pages(result, out)
    return out


def save_arrays(result, path: Path) -> None:
    """Saves the result's arrays, truth, error budget and landings to an npz file.

    Uncompressed: the default run's arrays are about 290 MB, and compressing
    them would take tens of seconds.
    """
    arrays = {name: getattr(result, name) for name in TRIAL_ARRAYS}
    arrays["r95"] = result.r95
    for name in TRUTH_ARRAYS:
        arrays[f"truth_{name}"] = getattr(result.truth, name)
    budget = getattr(result, "budget", None)
    if budget is not None:
        sources = list(budget.by_source)
        arrays.update(
            budget_t=budget.total.t,
            budget_total_var=budget.total.var,
            budget_total_cep=budget.total.cep,
            budget_sources=np.array(sources),
            budget_source_var=np.stack([budget.by_source[s].var for s in sources]),
            budget_source_cep=np.stack([budget.by_source[s].cep for s in sources]),
        )
    if landings := figures.landing_results(result):
        arrays.update(
            landing_names=np.array([name for name, _, _ in landings]),
            landing_azimuth=np.stack([trials.azimuth for _, trials, _ in landings]),
            landing_elevation=np.stack([trials.elevation for _, trials, _ in landings]),
            landing_success=np.stack([trials.success for _, trials, _ in landings]),
        )
    np.savez(path, **arrays)


def _new_folder(folder: Path, result, now: datetime) -> Path:
    mission = Path(result.config.get("trajectory_path") or "run").stem
    base = f"{mission}_{now:%Y-%m-%d_%H%M%S}"
    out, n = folder / base, 2
    while out.exists():                  # two exports in the same second
        out, n = folder / f"{base}-{n}", n + 1
    out.mkdir(parents=True)
    return out


def _summary(result) -> Table:
    """The CEP tab's table, or an empty one for a flight under an hour."""
    table = cep_table(result, figures.horizontal_error_nm(result))
    if table is not None:
        return table
    rows = ["50th percentile (NM)", "95th percentile (NM)"]
    if getattr(result, "budget", None) is not None:
        rows.append("Predicted CEP (NM)")
    return Table([], rows, [[] for _ in rows])


def _write_table(path: Path, first: str, table: Table) -> None:
    """Writes a table one row per column of the on-screen table."""
    with open(path, "w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow([first, *table.rows])
        for col, label in enumerate(table.columns):
            writer.writerow([label, *(cells[col] for cells in table.cells)])


def _write_landings(path: Path, landings) -> None:
    """Writes figures.landing_results, probabilities from 0 to 1.

    The prediction's column is empty for a result without a budget.
    """
    with open(path, "w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["landing", "time at decision height (s)", "azimuth limit (deg)",
                         "elevation limit (deg)", "trials", "successes", "P(success)",
                         "95% interval low", "95% interval high", "predicted P(success)"])
        for name, trials, prediction in landings:
            gate = trials.gate
            writer.writerow([
                name, f"{gate.t:.1f}", f"{np.degrees(gate.azimuth_limit):g}",
                f"{np.degrees(gate.elevation_limit):g}", len(trials.success),
                np.count_nonzero(trials.success),
                *(f"{p:.4f}" for p in (trials.probability, *trials.interval)),
                "" if prediction is None else f"{prediction.probability:.4f}"])


def _version() -> str:
    try:
        return metadata.version("ins_sim")
    except metadata.PackageNotFoundError:
        return "unknown"


def _write_config(path: Path, result, now: datetime) -> None:
    config = {
        **result.config,
        "seed": getattr(result, "seed", None),
        "n_trials_completed": result.n_trials,
        "ins_sim_version": _version(),
        "exported": now.isoformat(timespec="seconds"),
    }
    path.write_text(json.dumps(config, indent=2), encoding="utf-8")


def _copy_pages(result, out: Path) -> None:
    """Copies the HTML pages into ``plots/``, with plotly.js beside the folder."""
    plots = out / "plots"
    plots.mkdir()
    pages = getattr(result, "pages", None)
    if pages is None:
        write_pages(result, plots)       # also writes plotly.min.js beside plots/
        return
    for page in pages:
        shutil.copy2(page.path, plots / page.path.name)
    if pages:
        shutil.copy2(pages[0].path.parent.parent / PLOTLY_JS, out / PLOTLY_JS)
