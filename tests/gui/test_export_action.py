"""File -> Export results... saves the run on screen (#22).

The app runs offscreen in a subprocess: export is disabled before a run,
enabled after it, and exporting into a given folder writes the files in
the background and logs the folder. Skipped without PySide6.
"""

import json
import os
import subprocess
import sys
import textwrap
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("PySide6.QtWebEngineWidgets")

_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow

    folder = sys.argv[1]
    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    w.iterations_spinbox.setValue(2)
    w.dt_spinbox.setValue(5.0)
    report = {"before": w.export_action.isEnabled(),
              "shortcut": w.export_action.shortcut().toString()}

    def poll_run():
        if w.is_running() or w.last_result is None:
            return QTimer.singleShot(100, poll_run)
        report["after_run"] = w.export_action.isEnabled()
        w.export_results(folder)
        report["while_exporting"] = [w.export_action.isEnabled(),
                                     w.run_button.isEnabled()]
        QTimer.singleShot(100, poll_export)

    def poll_export():
        if w.is_exporting():
            return QTimer.singleShot(100, poll_export)
        report["after_export"] = [w.export_action.isEnabled(), w.run_button.isEnabled()]
        report["log"] = w.log_view.toPlainText()
        report["bar_shown"] = not w.message_bar.isHidden()
        report["n_trials"] = w.last_result.n_trials
        w.clear_results()
        report["after_clear"] = w.export_action.isEnabled()
        app.quit()

    QTimer.singleShot(0, w.run_button.click)
    QTimer.singleShot(100, poll_run)
    QTimer.singleShot(120_000, lambda: app.exit(3))   # watchdog: never hang CI
    code = app.exec()
    print("REPORT", json.dumps(report), flush=True)
    sys.exit(code)
""")


def test_export_writes_the_run_and_logs_the_folder(tmp_path):
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT, str(tmp_path)],
                          capture_output=True, text=True, timeout=240, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    assert report["before"] is False and report["shortcut"] == "Ctrl+E"
    assert report["after_run"] is True
    assert report["while_exporting"] == [False, False]
    assert report["after_export"] == [True, True]
    assert report["bar_shown"] is False
    assert report["after_clear"] is False

    [out] = [p for p in tmp_path.iterdir() if p.is_dir()]
    assert out.name.startswith("bqn_departure_")
    assert f"Exported to {out}" in report["log"]
    assert {p.name for p in out.iterdir()} == {
        "results.npz", "summary.csv", "budget.csv", "config.json", "plots",
        "plotly.min.js"}
    assert len(list((out / "plots").glob("*.html"))) == 7
    config = json.loads((out / "config.json").read_text(encoding="utf-8"))
    assert config["seed"] == 42 and config["n_trials_completed"] == report["n_trials"]
    with np.load(out / "results.npz") as data:
        assert data["est_L_b"].shape[0] == report["n_trials"]


_CLOSE_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow

    folder = sys.argv[1]
    app = QApplication(sys.argv)
    app.setQuitOnLastWindowClosed(False)   # read the log after the close
    w = MainWindow()
    w.show()
    w.iterations_spinbox.setValue(2)
    w.dt_spinbox.setValue(5.0)
    report = {}

    def poll_run():
        if w.is_running() or w.last_result is None:
            return QTimer.singleShot(100, poll_run)
        w.export_results(folder)
        w.close()
        report["open_while_exporting"] = [w.isVisible(), w.is_exporting()]
        QTimer.singleShot(100, poll_close)

    def poll_close():
        if w.isVisible():
            return QTimer.singleShot(100, poll_close)
        report["log"] = w.log_view.toPlainText()
        app.quit()

    QTimer.singleShot(0, w.run_button.click)
    QTimer.singleShot(100, poll_run)
    QTimer.singleShot(120_000, lambda: app.exit(3))   # watchdog: never hang CI
    code = app.exec()
    print("REPORT", json.dumps(report), flush=True)
    sys.exit(code)
""")


def test_closing_during_an_export_waits_for_it(tmp_path):
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _CLOSE_SCRIPT, str(tmp_path)],
                          capture_output=True, text=True, timeout=240, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    assert report["open_while_exporting"] == [True, True]
    assert "The window closes when the export finishes..." in report["log"]
    [out] = [p for p in tmp_path.iterdir() if p.is_dir()]
    assert f"Exported to {out}" in report["log"]
    assert len(list((out / "plots").glob("*.html"))) == 7
    with np.load(out / "results.npz") as data:
        assert data["est_L_b"].shape[0] == 2
