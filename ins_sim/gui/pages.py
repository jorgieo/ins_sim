"""The result pages: each tab's plotly figure written as HTML, and its table.

Qt-free, like ins_sim.gui.figures, so the simulation worker can build the
pages off the GUI thread and the tests can run without Qt. `write_pages`
returns one `Page` per tab; the visualization panel only shows them.

The intermediate results several pages need (the position errors, the
horizontal error and the budget shares) are computed once per run.
"""

from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from plotly.offline import get_plotlyjs

from ins_sim.gui import figures

#: The tabs in display order: (slug, title). The slug names the
#: visualization checkbox and the page's HTML file.
PAGES = (
    ("cep",             "CEP"),
    ("error_budget",    "Error Budget"),
    ("landings",        "Landings"),
    ("attitude_errors", "Attitude Errors"),
    ("velocity_errors", "Velocity Errors"),
    ("position_errors", "Position Errors"),
    ("trajectory_3d",   "3D Trajectory"),
    ("map",             "Map"),
)

#: The plotly.js bundle every page loads, written once next to the run folders.
PLOTLY_JS = "plotly.min.js"


@dataclass
class Table:
    """The text of a table shown under a plot.

    Attributes:
        columns: Column headers.
        rows: Row headers.
        cells: Cell text, ``cells[row][col]``.
    """

    columns: list[str]
    rows: list[str]
    cells: list[list[str]]


@dataclass
class Page:
    """One result tab, ready to show.

    Attributes:
        slug: The visualization's key, e.g. ``"cep"``.
        title: The tab title.
        path: The page's HTML file.
        table: The table under the plot, or None.
    """

    slug: str
    title: str
    path: Path
    table: Table | None = None


def selected_pages(result) -> list[tuple[str, str]]:
    """The (slug, title) of every page a result shows, in tab order.

    Honors the checkboxes in ``result.config["visualizations"]``, and skips
    the Error Budget page when the result has no budget and the Landings
    page when the mission has no landing.
    """
    enabled = result.config.get("visualizations", {})
    empty = set()
    if getattr(result, "budget", None) is None:
        empty.add("error_budget")
    if not getattr(result.truth, "landings", ()):
        empty.add("landings")
    return [(slug, title) for slug, title in PAGES
            if enabled.get(slug, False) and slug not in empty]


def write_pages(result, directory: Path, delta_r_eb_n=None,
                on_page: Callable[[int, int], None] | None = None,
                should_stop: Callable[[], bool] | None = None) -> list[Page]:
    """Builds the selected pages of a result and writes their HTML.

    The pages load plotly.js from ``../plotly.min.js``: it is written once
    into the parent of ``directory``, so every run's folder shares it.

    Args:
        result: A SimulationResult (or an object shaped like one).
        directory: An existing folder for this run's HTML files.
        delta_r_eb_n: The result's position errors, if already computed
            (see figures.position_errors).
        on_page: Called as ``on_page(done, total)`` after each page.
        should_stop: Polled before each page; when it returns True, no
            further pages are built.

    Returns:
        list[Page]: The pages written, in tab order. Fewer than selected
            when stopped.
    """
    directory = Path(directory)
    plotly_js = directory.parent / PLOTLY_JS
    if not plotly_js.exists():
        plotly_js.write_text(get_plotlyjs(), encoding="utf-8")

    selected = selected_pages(result)
    slugs = {slug for slug, _ in selected}
    budget = getattr(result, "budget", None)
    if slugs & {"cep", "position_errors", "trajectory_3d", "map"} and delta_r_eb_n is None:
        delta_r_eb_n = figures.position_errors(result)
    horiz_err_nm = (figures.horizontal_error_nm(result, delta_r_eb_n)
                    if slugs & {"cep", "map"} else None)
    shares = figures.horizontal_shares(budget) if "error_budget" in slugs else None

    builders = {
        "cep": lambda: figures.figure_cep(result, horiz_err_nm),
        "error_budget": lambda: figures.figure_error_budget(result, shares),
        "landings": lambda: figures.figure_landings(result),
        "attitude_errors": lambda: figures.figure_attitude(result),
        "velocity_errors": lambda: figures.figure_velocity(result),
        "position_errors": lambda: figures.figure_position(result, delta_r_eb_n),
        "trajectory_3d": lambda: figures.figure_trajectory_3d(result, delta_r_eb_n),
        "map": lambda: figures.figure_map(result, horiz_err_nm),
    }
    tables = {
        "cep": lambda: cep_table(result, horiz_err_nm),
        "error_budget": lambda: budget_table(budget, shares),
    }

    pages = []
    for done, (slug, title) in enumerate(selected, start=1):
        if should_stop is not None and should_stop():
            break
        path = directory / f"{slug}.html"
        builders[slug]().write_html(str(path), include_plotlyjs=f"../{PLOTLY_JS}",
                                    config={"scrollZoom": True})
        table = tables[slug]() if slug in tables else None
        pages.append(Page(slug, title, path, table))
        if on_page is not None:
            on_page(done, len(selected))
    return pages


def cep_table(result, horiz_err_nm) -> Table | None:
    """Ensemble percentiles at whole-hour marks, shown under the CEP plot.

    One column per whole hour of flight; rows are the 50th (CEP) and
    95th percentile of the runs' horizontal error at that instant, then the
    covariance analysis's predicted CEP when the result has a budget.

    Args:
        result: The SimulationResult.
        horiz_err_nm: Its horizontal errors [NM], shape (n_trials, M).

    Returns:
        Table | None: None when the flight is shorter than one hour.
    """
    t = result.truth.t
    hours = range(1, int(t[-1] // 3600.0) + 1)
    if len(hours) == 0:
        return None
    budget = getattr(result, "budget", None)
    rows = ["50th percentile (NM)", "95th percentile (NM)"]
    if budget is not None:
        rows.append("Predicted CEP (NM)")
    cells = [[] for _ in rows]
    for h in hours:
        idx = int(np.argmin(np.abs(t - h * 3600.0)))
        values = [np.percentile(horiz_err_nm[:, idx], pct) for pct in (50, 95)]
        if budget is not None:
            k = int(np.argmin(np.abs(budget.total.t - h * 3600.0)))
            values.append(budget.total.cep[k] / figures.NM)
        for row, value in zip(cells, values):
            row.append(f"{value:.2f}")
    return Table([str(h) for h in hours], rows, cells)


def budget_table(budget, shares) -> Table:
    """Each source's predicted CEP on its own, and its share of the variance.

    One column per whole hour of flight, or the end of the flight when it
    is shorter than an hour; one row per error source, then the total.

    Args:
        budget: The ErrorBudget of the covariance analysis.
        shares: Its horizontal variance shares (figures.horizontal_shares).
    """
    t = budget.total.t
    marks = [h * 3600.0 for h in range(1, int(t[-1] // 3600.0) + 1)] or [t[-1]]
    cols = [int(np.argmin(np.abs(t - mark))) for mark in marks]
    names = list(budget.by_source)
    columns = [f"{t[k] / 3600.0:g} h" if t[-1] >= 3600.0 else f"{t[k] / 60.0:.0f} min"
               for k in cols]
    rows = ([f"{name}: CEP alone (NM), share" for name in names]
            + ["All sources: predicted CEP (NM)"])
    cells = [[f"{budget.by_source[name].cep[k] / figures.NM:.2f}  ({shares[row, k]:.0f}%)"
              for k in cols] for row, name in enumerate(names)]
    cells.append([f"{budget.total.cep[k] / figures.NM:.2f}" for k in cols])
    return Table(columns, rows, cells)
