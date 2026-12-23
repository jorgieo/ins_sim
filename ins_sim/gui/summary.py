"""The headline numbers of a run, shown as cards above the result tabs.

Qt-free, like ins_sim.gui.pages, so the worker can compute the cards off
the GUI thread and the tests can check them without Qt. The values come
from the same computations as the CEP table, the Error Budget table and
the log, so the three always agree.
"""

from dataclasses import dataclass

import numpy as np

from ins_sim.evaluation.landing import landing_assessment, landing_prediction
from ins_sim.gui import figures

#: The value shown before a run, and wherever a number doesn't apply.
NONE = "—"


@dataclass
class Card:
    """One summary card: a title, a large value and a line of detail."""

    title: str
    value: str
    detail: str = ""


#: The titles of the cards every run has, in display order.
TITLES = ("CEP at 1 h", "CEP at the end", "CEP drift", "95% error at the end",
          "Largest error source", "Run")


def empty_cards() -> list[Card]:
    """The cards before a run: every value is a dash."""
    return [Card(title, NONE) for title in TITLES]


def _duration(seconds: float) -> str:
    return f"{seconds / 3600.0:.1f} h" if seconds >= 3600.0 else f"{seconds / 60.0:.0f} min"


def summary_cards(result, horiz_err_nm=None) -> list[Card]:
    """The summary cards of a result: the `TITLES`, then one per landing.

    Args:
        result: A SimulationResult (or an object shaped like one).
        horiz_err_nm: Its horizontal errors [NM], shape (n_trials, M), if
            already computed (see figures.horizontal_error_nm).

    Returns:
        list[Card]: The six cards of `TITLES`, in that order, then the
            `landing_cards`. A value that doesn't apply, such as the CEP at
            1 h of a shorter flight, is a dash.
    """
    t = result.truth.t
    if horiz_err_nm is None:
        horiz_err_nm = figures.horizontal_error_nm(result)
    cep, coeffs = figures.cep_fit(t / 3600.0, horiz_err_nm)
    budget = getattr(result, "budget", None)

    def predicted(at_s: float) -> str:
        if budget is None:
            return ""
        k = int(np.argmin(np.abs(budget.total.t - at_s)))
        return f"predicted {budget.total.cep[k] / figures.NM:.2f} NM"

    # CEP at 1 h: the same nearest sample as the CEP table's first column.
    if t[-1] >= 3600.0:
        idx = int(np.argmin(np.abs(t - 3600.0)))
        cep_1h = Card(TITLES[0], f"{np.percentile(horiz_err_nm[:, idx], 50):.2f} NM",
                      predicted(3600.0))
    else:
        cep_1h = Card(TITLES[0], NONE, "flight under 1 h")

    end_detail = ", ".join(filter(None, [predicted(t[-1]), f"after {_duration(t[-1])}"]))
    cep_end = Card(TITLES[1], f"{cep[-1]:.2f} NM", end_detail)

    if t[-1] >= 3600.0 and coeffs is not None:
        drift = Card(TITLES[2], f"{coeffs[0]:.2f} NM/h", "fit over the first hour")
    else:
        drift = Card(TITLES[2], NONE, "flight under 1 h")

    r95_end = result.r95[-1]
    error_end = Card(TITLES[3], f"{r95_end / figures.NM:.2f} NM", f"{r95_end:.1f} m, 3-D")

    if budget is None:
        largest = Card(TITLES[4], NONE, "no covariance analysis")
    else:
        shares = figures.horizontal_shares(budget)[:, -1]
        names = list(budget.by_source)
        i = int(np.argmax(shares))
        largest = Card(TITLES[4], names[i], f"{shares[i]:.0f}% of the predicted variance")

    config = getattr(result, "config", None) or {}
    requested = config.get("n_iterations", result.n_trials)
    trials = (f"{result.n_trials} trials" if result.n_trials >= requested
              else f"{result.n_trials} of {requested} trials")
    vertical = "baro-aided" if config.get("baro_aiding", True) else "unaided vertical"
    parts = [config.get("mechanization", "basic"), vertical]
    elapsed = getattr(result, "elapsed_s", 0.0)
    if elapsed:
        parts.append(f"{elapsed:.1f} s")
    run = Card(TITLES[5], trials, " · ".join(parts))

    return [cep_1h, cep_end, drift, error_end, largest, run, *landing_cards(result)]


def _percent(p: float) -> str:
    """A probability as a whole percentage, never rounded to a certain 0% or 100%.

    >>> [_percent(p) for p in (0.0, 0.002, 0.364, 0.998, 1.0)]
    ['0%', '<1%', '36%', '>99%', '100%']
    """
    if 0.0 < p < 0.01:
        return "<1%"
    if 0.99 < p < 1.0:
        return ">99%"
    return f"{100.0 * p:.0f}%"


def landing_cards(result) -> list[Card]:
    """One card per landing, in the order flown: its probability of success.

    The value is the share of the trials that succeed at the landing's
    decision height, and the detail its 95% interval and, when the result
    has a budget, the covariance analysis's prediction.

    Args:
        result: A SimulationResult (or an object shaped like one).

    Returns:
        list[Card]: Empty when the mission has no landing.
    """
    if not getattr(result.truth, "landings", ()):
        return []
    budget = getattr(result, "budget", None)
    trials = landing_assessment(result.truth, result)
    predicted = ([None] * len(trials) if budget is None
                 else landing_prediction(result.truth, budget.total))
    cards = []
    for number, (landing, prediction) in enumerate(zip(trials, predicted, strict=True), start=1):
        low, high = landing.interval
        detail = f"95% interval {_percent(low)} to {_percent(high)}"
        if prediction is not None:
            detail += f", predicted {_percent(prediction.probability)}"
        cards.append(Card(f"P(success): {figures.landing_name(landing.gate, number)}",
                          _percent(landing.probability), detail))
    return cards
