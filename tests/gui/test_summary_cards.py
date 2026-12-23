"""The summary cards in the window (#20).

The app runs offscreen in a subprocess: dashes before a run, the run's
numbers after it (matching the CEP table and the log), and dashes again
after Clear results. Skipped without PySide6.
"""

import json
import os
import re
import subprocess
import sys
import textwrap

import pytest

pytest.importorskip("PySide6.QtWebEngineWidgets")

_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow

    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    w.iterations_spinbox.setValue(2)
    w.dt_spinbox.setValue(5.0)
    report = {"before": w.summary_cards.values()}

    def poll():
        if w.is_running() or w.last_result is None:
            return QTimer.singleShot(100, poll)
        report["after"] = w.summary_cards.values()
        table = w.visualization_panel._tabs["cep"].table
        report["cep_table"] = [[table.item(r, c).text()
                                for c in range(table.columnCount())]
                               for r in range(table.rowCount())]
        report["log"] = w.log_view.toPlainText()
        w.clear_results()
        report["cleared"] = w.summary_cards.values()
        app.quit()

    QTimer.singleShot(0, w.run_button.click)
    QTimer.singleShot(100, poll)
    QTimer.singleShot(120_000, lambda: app.exit(3))   # watchdog: never hang CI
    code = app.exec()
    print("REPORT", json.dumps(report), flush=True)
    sys.exit(code)
""")


def test_the_cards_show_the_runs_numbers():
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT],
                          capture_output=True, text=True, timeout=240, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    titles = ["CEP at 1 h", "CEP at the end", "CEP drift", "95% error at the end",
              "Largest error source", "Run"]
    assert [card[:2] for card in report["before"]] == [[t, "—"] for t in titles]
    assert report["cleared"] == report["before"]

    cards = {title: (value, detail) for title, value, detail in report["after"]}
    assert list(cards) == titles
    cep_50, _, predicted = (row[0] for row in report["cep_table"])
    assert cards["CEP at 1 h"] == (f"{cep_50} NM", f"predicted {predicted} NM")

    end_m = re.search(r"end: ([\d.]+) m", report["log"]).group(1)
    assert cards["95% error at the end"][1] == f"{end_m} m, 3-D"
    end_cep = re.search(r"Predicted CEP at the end: ([\d.]+) NM", report["log"]).group(1)
    assert cards["CEP at the end"][1].startswith(f"predicted {end_cep} NM, after ")
    plots_s = re.search(r"Plots ready after ([\d.]+) s", report["log"]).group(1)
    assert cards["Run"] == ("2 trials", f"basic · baro-aided · {plots_s} s")
    assert cards["CEP drift"][0].endswith(" NM/h")
    assert cards["Largest error source"][1].endswith("% of the predicted variance")


_LANDING_MISSION = """format: 2
simulation_time: {dt_s: 1.0}
start:
  airborne: {lat_deg: 18.5, lon_deg: -67.4, alt_ft: 2000, heading_deg: 80, speed_kt: 160}
phases:
  - type: landing
    label: <b>Full</b> stop
    site: {lat_deg: 18.5, lon_deg: -67.1, elevation_ft: 200, heading_deg: 80}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 120}
"""

_LANDING_SCRIPT = textwrap.dedent("""
    import json, sys
    from pathlib import Path
    from PySide6.QtCore import Qt
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.summary import Card, empty_cards
    from ins_sim.gui.widgets import SummaryCards
    from ins_sim.gui.workers import SimulationWorker

    app = QApplication(sys.argv)
    results, errors = [], []
    worker = SimulationWorker({"trajectory_path": sys.argv[1], "n_iterations": 3, "dt_s": 1.0})
    worker.simulation_finished.connect(results.append)
    worker.error_occurred.connect(errors.append)
    worker.run()
    assert not errors, errors

    w = SummaryCards()
    w.resize(1000, 200)
    w.show()

    def shown():
        app.processEvents()
        visible = [f for f in w._frames if f.isVisible()]
        assert len(visible) == len(w.values())
        return {"cards": w.values(), "rows": len({f.y() for f in visible}),
                "columns": len({f.x() for f in visible})}

    report = {"before": shown()}
    w.show_cards(results[0].summary)
    report["landing"] = shown()
    assert w._cards[6][0].textFormat() == Qt.TextFormat.PlainText
    w.show_cards(empty_cards() + [Card(f"P(success): Landing {i}", "50%") for i in range(1, 8)])
    report["seven"] = shown()
    w.clear()
    report["cleared"] = shown()
    print("REPORT", json.dumps(report), flush=True)
""")


def test_a_run_with_a_landing_adds_its_card_and_clearing_removes_it(tmp_path):
    mission = tmp_path / "landing.yaml"
    mission.write_text(_LANDING_MISSION, encoding="utf-8")
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _LANDING_SCRIPT, str(mission)],
                          capture_output=True, text=True, timeout=240, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    assert len(report["before"]["cards"]) == 6 and report["before"]["rows"] == 1
    assert len(report["landing"]["cards"]) == 7 and report["landing"]["rows"] == 2
    title, value, detail = report["landing"]["cards"][6]
    assert title == "P(success): <b>Full</b> stop"          # as written, not as rich text
    assert re.fullmatch(r"\d+%", value)
    assert re.fullmatch(r"95% interval [<>]?\d+% to [<>]?\d+%, predicted [<>]?\d+%", detail)
    assert (report["seven"]["rows"], report["seven"]["columns"]) == (3, 6)
    assert report["cleared"] == report["before"]
