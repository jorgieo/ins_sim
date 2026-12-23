"""Unit tests for the Qt-free result pages (ins_sim.gui.pages, #16).

Uses the synthetic results of test_figures, so no Qt and no real run.
"""

import numpy as np
import pytest

from ins_sim.gui import figures, pages
from test_figures import N_TRIALS, _synthetic_result, _with_budget, _with_landings

ALL = {slug: True for slug, _ in pages.PAGES}


def _result(budget=True, **visualizations):
    result = _synthetic_result()
    if budget:
        _with_budget(result)
    result.config = {"visualizations": {**ALL, **visualizations}}
    return result


@pytest.fixture
def run_dir(tmp_path):
    directory = tmp_path / "run-1"
    directory.mkdir()
    return directory


def test_writes_the_selected_pages_in_tab_order(run_dir):
    written = pages.write_pages(_result(map=False, velocity_errors=False), run_dir)

    assert [p.title for p in written] == ["CEP", "Error Budget", "Attitude Errors",
                                          "Position Errors", "3D Trajectory"]
    assert all(p.path.parent == run_dir and p.path.is_file() for p in written)
    assert sorted(f.name for f in run_dir.iterdir()) == sorted(
        p.path.name for p in written)


def test_skips_the_error_budget_without_a_budget(run_dir):
    written = pages.write_pages(_result(budget=False), run_dir)
    assert "error_budget" not in [p.slug for p in written]
    assert len(written) == len(pages.PAGES) - 2              # nor landings, with none flown


def test_pages_share_one_plotly_bundle_beside_the_run_folders(run_dir):
    first = pages.write_pages(_result(), run_dir)
    second_dir = run_dir.parent / "run-2"
    second_dir.mkdir()
    pages.write_pages(_result(), second_dir)

    bundle = run_dir.parent / pages.PLOTLY_JS
    assert bundle.is_file() and bundle.stat().st_size > 1_000_000
    for page in first:
        html = page.path.read_text(encoding="utf-8")
        assert f'src="../{pages.PLOTLY_JS}"' in html
        assert page.path.stat().st_size < bundle.stat().st_size   # not inlined


def test_cep_table_holds_the_hourly_percentiles_and_the_prediction(run_dir):
    result = _result()
    cep = next(p for p in pages.write_pages(result, run_dir) if p.slug == "cep")

    horiz = figures.horizontal_error_nm(result)
    t = result.truth.t
    assert cep.table.columns == ["1", "2"]                   # a 2-hour flight
    assert cep.table.rows == ["50th percentile (NM)", "95th percentile (NM)",
                              "Predicted CEP (NM)"]
    for col, hour in enumerate((1, 2)):
        idx = int(np.argmin(np.abs(t - hour * 3600.0)))
        k = int(np.argmin(np.abs(result.budget.total.t - hour * 3600.0)))
        expected = [np.percentile(horiz[:, idx], 50), np.percentile(horiz[:, idx], 95),
                    result.budget.total.cep[k] / figures.NM]
        assert [row[col] for row in cep.table.cells] == [f"{v:.2f}" for v in expected]


def test_cep_table_is_left_out_for_a_flight_under_an_hour(run_dir):
    result = _result(budget=False)
    result.truth.t = result.truth.t / 4.0                    # 30 minutes
    cep = next(p for p in pages.write_pages(result, run_dir) if p.slug == "cep")
    assert cep.table is None


def test_budget_table_has_a_row_per_source_and_the_total(run_dir):
    result = _result()
    page = next(p for p in pages.write_pages(result, run_dir) if p.slug == "error_budget")
    names = list(result.budget.by_source)
    shares = figures.horizontal_shares(result.budget)

    t = result.budget.total.t                     # ends just short of 2 h
    k = int(np.argmin(np.abs(t - 3600.0)))
    assert page.table.columns == [f"{t[k] / 3600.0:g} h"]
    assert page.table.rows == ([f"{n}: CEP alone (NM), share" for n in names]
                               + ["All sources: predicted CEP (NM)"])
    assert page.table.cells[1][0] == (
        f"{result.budget.by_source[names[1]].cep[k] / figures.NM:.2f}  ({shares[1, k]:.0f}%)")


def test_reports_each_page_and_stops_when_asked(run_dir):
    done = []
    written = pages.write_pages(_result(), run_dir, on_page=lambda d, n: done.append((d, n)),
                                should_stop=lambda: len(done) >= 2)
    assert done == [(1, 7), (2, 7)]
    assert [p.slug for p in written] == ["cep", "error_budget"]


def test_shared_position_errors_give_the_same_figures():
    result = _result()
    delta_r = figures.position_errors(result)
    horiz = figures.horizontal_error_nm(result, delta_r)

    shared = figures.figure_cep(result, horiz).data[0].y
    own = figures.figure_cep(result).data[0].y
    np.testing.assert_array_equal(np.asarray(shared, float), np.asarray(own, float))
    assert figures.figure_map(result, horiz).data[0].lat.shape == \
        figures.figure_map(result).data[0].lat.shape
    assert len(horiz) == N_TRIALS


def test_the_landings_page_needs_a_landing(run_dir):
    result = _result()
    assert "landings" not in dict(pages.selected_pages(result))
    _with_landings(result, [("Full stop", 1.0)])
    result.config = {"visualizations": {"landings": True}}
    page, = pages.write_pages(result, run_dir)
    assert (page.slug, page.title) == ("landings", "Landings")
    assert "Full stop: " in page.path.read_text(encoding="utf-8")
