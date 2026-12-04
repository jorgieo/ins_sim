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
