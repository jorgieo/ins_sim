"""Saving a run's results to a folder (ins_sim.gui.export, #22).

Uses the synthetic results of test_figures, so no Qt and no real run.
"""

import csv
import json
from datetime import datetime

import numpy as np
import pytest

from ins_sim.gui import export, figures, pages
from test_figures import M, N_TRIALS, _synthetic_result, _with_budget, _with_landings

NOW = datetime(2026, 12, 3, 14, 15, 2)


def _result(tmp_path, budget=True, with_pages=True):
    result = _with_budget(_synthetic_result()) if budget else _synthetic_result()
    if not budget:
        result.budget = None
    rng = np.random.default_rng(1)
    result.truth.omega_ib_b = rng.normal(size=(M, 3))
    result.truth.f_ib_b = rng.normal(size=(M, 3))
    result.truth.g = np.full(M, 9.8)
    result.config = {"trajectory_path": "/missions/bqn_departure.yaml",
                     "imu_spec_path": "/specs/imu_spec.yaml", "n_iterations": 10,
                     "dt_s": 0.1, "baro_aiding": True, "mechanization": "basic",
                     "oversample": None,
                     "visualizations": {slug: slug in ("cep", "error_budget", "map")
                                        for slug, _ in pages.PAGES}}
    result.seed = 42
    result.pages = None
    if with_pages:
        run_dir = tmp_path / "session" / "run-1"
        run_dir.mkdir(parents=True)
        result.pages = pages.write_pages(result, run_dir)
    return result


def _read_csv(path):
    with open(path, newline="", encoding="utf-8") as fh:
        return list(csv.reader(fh))


def test_the_arrays_reload_equal(tmp_path):
    result = _result(tmp_path)
    out = export.export_run(result, tmp_path, NOW)

    with np.load(out / "results.npz") as data:
        for name in export.TRIAL_ARRAYS:
            np.testing.assert_array_equal(data[name], getattr(result, name))
        np.testing.assert_array_equal(data["r95"], result.r95)
        for name in export.TRUTH_ARRAYS:
            np.testing.assert_array_equal(data[f"truth_{name}"], getattr(result.truth, name))
        budget = result.budget
        sources = list(budget.by_source)
        assert list(data["budget_sources"]) == sources
        np.testing.assert_array_equal(data["budget_t"], budget.total.t)
        np.testing.assert_array_equal(data["budget_total_var"], budget.total.var)
        np.testing.assert_array_equal(data["budget_total_cep"], budget.total.cep)
        for i, source in enumerate(sources):
            np.testing.assert_array_equal(data["budget_source_var"][i], budget.by_source[source].var)
            np.testing.assert_array_equal(data["budget_source_cep"][i], budget.by_source[source].cep)


def test_the_csv_files_match_the_tables_on_screen(tmp_path):
    result = _result(tmp_path)
    out = export.export_run(result, tmp_path, NOW)

    shown = next(p.table for p in result.pages if p.slug == "cep")
    rows = _read_csv(out / "summary.csv")
    assert rows[0] == ["hour", *shown.rows]
    assert rows[1:] == [[label, *(cells[c] for cells in shown.cells)]
                        for c, label in enumerate(shown.columns)]

    shown = next(p.table for p in result.pages if p.slug == "error_budget")
    rows = _read_csv(out / "budget.csv")
    assert rows[0] == ["time", *shown.rows]
    assert rows[1:] == [[label, *(cells[c] for cells in shown.cells)]
                        for c, label in enumerate(shown.columns)]


def test_a_flight_under_an_hour_writes_only_the_header(tmp_path):
    result = _result(tmp_path, budget=False, with_pages=False)
    result.truth.t = result.truth.t / 4.0                    # 30 minutes
    out = export.export_run(result, tmp_path, NOW)
    assert _read_csv(out / "summary.csv") == [
        ["hour", "50th percentile (NM)", "95th percentile (NM)"]]
    assert not (out / "budget.csv").exists()
    with np.load(out / "results.npz") as data:
        assert "budget_t" not in data


def test_the_config_names_the_settings_seed_and_version(tmp_path):
    result = _result(tmp_path)
    out = export.export_run(result, tmp_path, NOW)
    config = json.loads((out / "config.json").read_text(encoding="utf-8"))
    assert {k: config[k] for k in result.config} == result.config
    assert config["seed"] == 42
    assert config["n_trials_completed"] == result.n_trials
    assert config["ins_sim_version"] == export._version() != ""
    assert config["exported"] == "2026-12-03T14:15:02"


@pytest.mark.parametrize("with_pages", [True, False])
def test_the_pages_are_copied_with_plotly_beside_them(tmp_path, with_pages):
    result = _result(tmp_path, with_pages=with_pages)
    exports = tmp_path / "exports"
    exports.mkdir()
    out = export.export_run(result, exports, NOW)

    assert sorted(p.name for p in (out / "plots").iterdir()) == [
        "cep.html", "error_budget.html", "map.html"]
    assert (out / pages.PLOTLY_JS).stat().st_size > 1_000_000
    html = (out / "plots" / "cep.html").read_text(encoding="utf-8")
    assert f'src="../{pages.PLOTLY_JS}"' in html


def test_each_export_gets_its_own_folder(tmp_path):
    result = _result(tmp_path, with_pages=False)
    first = export.export_run(result, tmp_path, NOW)
    second = export.export_run(result, tmp_path, NOW)
    assert first.name == "bqn_departure_2026-12-03_141502"
    assert second.name == "bqn_departure_2026-12-03_141502-2"


@pytest.mark.parametrize("budget", [True, False])
def test_the_landings_are_exported(tmp_path, budget):
    result = _with_landings(_result(tmp_path, budget=budget, with_pages=False),
                            [("Full, stop", 1.0), (None, 3.0)])
    out = export.export_run(result, tmp_path, NOW)
    landings = figures.landing_results(result)

    header, *rows = _read_csv(out / "landings.csv")
    assert [row[0] for row in rows] == ["Full, stop", "Landing 2"]
    for row, limit, (_, trials, prediction) in zip(rows, (1.0, 3.0), landings, strict=True):
        cells = dict(zip(header, row, strict=True))
        assert float(cells["time at decision height (s)"]) == pytest.approx(trials.gate.t, abs=0.05)
        assert float(cells["azimuth limit (deg)"]) == float(cells["elevation limit (deg)"]) == limit
        assert (int(cells["trials"]), int(cells["successes"])) == (N_TRIALS, trials.success.sum())
        assert [float(cells[c]) for c in ("P(success)", "95% interval low", "95% interval high")
                ] == pytest.approx([trials.probability, *trials.interval], abs=1e-4)
        predicted = cells["predicted P(success)"]
        assert (float(predicted) == pytest.approx(prediction.probability, abs=1e-4)
                if budget else predicted == "")

    with np.load(out / "results.npz") as data:
        assert list(data["landing_names"]) == ["Full, stop", "Landing 2"]
        for i, (_, trials, _) in enumerate(landings):
            np.testing.assert_array_equal(data["landing_azimuth"][i], trials.azimuth)
            np.testing.assert_array_equal(data["landing_elevation"][i], trials.elevation)
            np.testing.assert_array_equal(data["landing_success"][i], trials.success)


def test_nothing_is_exported_for_a_mission_without_landings(tmp_path):
    out = export.export_run(_result(tmp_path, with_pages=False), tmp_path, NOW)
    assert not (out / "landings.csv").exists()
    with np.load(out / "results.npz") as data:
        assert not [name for name in data if name.startswith("landing")]
