"""The summary cards above the result tabs (ins_sim.gui.summary, #20).

Uses the synthetic results of test_figures, so no Qt and no real run.
"""

from dataclasses import replace

import numpy as np
import pytest

from ins_sim.evaluation.landing import landing_assessment, landing_prediction
from ins_sim.trajectory.kinematics import LandingGate
from ins_sim.gui import figures, pages, summary
from test_figures import _synthetic_result, _with_budget


def _result(budget=True):
    result = _with_budget(_synthetic_result()) if budget else _synthetic_result()
    if not budget:
        result.budget = None
    result.config = {"n_iterations": result.n_trials, "baro_aiding": True,
                     "mechanization": "basic"}
    result.elapsed_s = 12.34
    return result


def _cards(result):
    return {c.title: c for c in summary.summary_cards(result)}


def test_the_cards_match_the_tables_and_the_plot():
    result = _result()
    cards = _cards(result)
    assert list(cards) == list(summary.TITLES)

    horiz = figures.horizontal_error_nm(result)
    table = pages.cep_table(result, horiz)
    assert cards["CEP at 1 h"].value == f"{table.cells[0][0]} NM"
    assert cards["CEP at 1 h"].detail == f"predicted {table.cells[2][0]} NM"

    t = result.truth.t
    cep, (slope, _) = figures.cep_fit(t / 3600.0, horiz)
    assert cards["CEP at the end"].value == f"{cep[-1]:.2f} NM"
    assert cards["CEP at the end"].detail == (
        f"predicted {result.budget.total.cep[-1] / figures.NM:.2f} NM, after 2.0 h")
    assert cards["CEP drift"].value == f"{slope:.2f} NM/h"
    fit_name = next(tr.name for tr in figures.figure_cep(result).data
                    if tr.name.startswith("CEP linear fit"))
    assert fit_name == f"CEP linear fit  {slope:.2f} NM/hr"

    assert cards["95% error at the end"].value == f"{result.r95[-1] / figures.NM:.2f} NM"
    assert cards["95% error at the end"].detail == f"{result.r95[-1]:.1f} m, 3-D"


def test_the_largest_source_matches_the_budget_table():
    result = _result()
    shares = figures.horizontal_shares(result.budget)
    table = pages.budget_table(result.budget, shares)
    # The table's last column is the end of the flight (2 h here).
    last = [row[-1] for row in table.cells[:-1]]
    percents = [float(cell.split("(")[1].rstrip("%)")) for cell in last]
    i = int(np.argmax(shares[:, -1]))
    card = _cards(result)["Largest error source"]
    assert card.value == list(result.budget.by_source)[i]
    assert card.detail == f"{percents[i]:.0f}% of the predicted variance"


def test_the_run_card_names_the_trials_and_settings():
    result = _result()
    run = _cards(result)["Run"]
    assert run.value == f"{result.n_trials} trials"
    assert run.detail == "basic · baro-aided · 12.3 s"

    result.config.update(n_iterations=result.n_trials + 3, baro_aiding=False,
                         mechanization="precision")
    run = _cards(result)["Run"]
    assert run.value == f"{result.n_trials} of {result.n_trials + 3} trials"
    assert run.detail == "precision · unaided vertical · 12.3 s"


def test_a_short_flight_has_no_one_hour_values():
    result = _result()
    result.truth.t = result.truth.t / 4.0                    # 30 minutes
    cards = _cards(result)
    for title in ("CEP at 1 h", "CEP drift"):
        assert (cards[title].value, cards[title].detail) == (summary.NONE, "flight under 1 h")
    assert cards["CEP at the end"].detail.endswith("after 30 min")


def test_without_a_budget_the_predictions_are_dashes():
    cards = _cards(_result(budget=False))
    assert cards["CEP at 1 h"].detail == ""
    assert cards["CEP at the end"].detail == "after 2.0 h"
    assert cards["Largest error source"].value == summary.NONE


def test_the_empty_cards_are_dashes():
    assert [(c.title, c.value) for c in summary.empty_cards()] == [
        (title, summary.NONE) for title in summary.TITLES]


def _with_landings(result, limits_deg):
    """Adds a landing per limit [deg]: an early gate, 1200 m from its aim point."""
    truth = result.truth
    truth.tau_i = truth.t[1] - truth.t[0]
    truth.landings = tuple(
        LandingGate(phase=i, label=label, t=(i + 0.5) * truth.tau_i, heading=0.3,
                    distance=1200.0, height=60.0, azimuth_limit=np.radians(limit),
                    elevation_limit=np.radians(limit))
        for i, (label, limit) in enumerate(limits_deg))
    if result.budget is not None:                            # a real one ends with the truth
        total = result.budget.total
        result.budget = result.budget._replace(
            total=replace(total, t=np.append(total.t[:-1], truth.t[-1])))
    return result


def test_each_landing_has_a_card_after_the_others():
    result = _with_landings(_result(), [("Full stop", 1.0), (None, 3.0)])
    cards = summary.summary_cards(result)
    assert [c.title for c in cards] == [
        *summary.TITLES, "P(success): Full stop", "P(success): Landing 2"]

    trials = landing_assessment(result.truth, result)
    predicted = landing_prediction(result.truth, result.budget.total)
    for card, landing, prediction in zip(cards[-2:], trials, predicted, strict=True):
        low, high = landing.interval
        assert card.value == f"{100 * landing.probability:.0f}%"
        assert card.detail == (f"95% interval {summary._percent(low)} to {summary._percent(high)}, "
                               f"predicted {summary._percent(prediction.probability)}")


@pytest.mark.parametrize("limit_deg, value, interval", [
    (90.0, "100%", "51% to 100%"), (1e-9, "0%", "0% to 49%")])
def test_a_landing_that_all_or_none_of_the_trials_make(limit_deg, value, interval):
    result = _with_landings(_result(budget=False), [("Only", limit_deg)])
    card = summary.landing_cards(result)[0]
    assert (card.value, card.detail) == (value, f"95% interval {interval}")   # nothing predicted


def test_without_landings_there_are_no_landing_cards():
    assert summary.landing_cards(_result()) == []
