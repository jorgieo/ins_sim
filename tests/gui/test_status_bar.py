"""The run's stage and elapsed time in a status bar, and fewer trial lines (#19).

The window test runs the app offscreen in a subprocess. Skipped without
PySide6.
"""

import json
import os
import re
import subprocess
import sys
import textwrap

import pytest

pytest.importorskip("PySide6.QtWebEngineWidgets")

from ins_sim.gui.workers import logs_trial  # noqa: E402


@pytest.mark.parametrize("n_total, expected", [
    (50, [5, 10, 15, 20, 25, 30, 35, 40, 45, 50]),
    (7, [1, 2, 3, 4, 5, 6, 7]),
    (1000, list(range(100, 1001, 100))),
    (1, [1]),
])
def test_a_trial_line_every_tenth_of_the_run(n_total, expected):
    assert [k for k in range(1, n_total + 1) if logs_trial(k, n_total)] == expected


_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow

    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    w.iterations_spinbox.setValue(20)
    w.dt_spinbox.setValue(5.0)
    stages, clocks = [], []
    report = {"before": [w.stage_label.text(), w.elapsed_label.isVisible()],
              "in_status_bar": w.progress_bar.parent() is not None
                               and w.statusBar().isAncestorOf(w.progress_bar)}

    def start():
        w.run_button.click()
        w._worker.stage_changed.connect(stages.append)
        report["started"] = [w.stage_label.text(), w.elapsed_label.isVisible()]
        QTimer.singleShot(100, poll)

    def poll():
        clocks.append(w.elapsed_label.text())
        if w.is_running():
            return QTimer.singleShot(100, poll)
        report["stages"] = stages
        report["clocks"] = clocks
        report["done"] = [w.stage_label.text(), w.elapsed_label.isVisible()]
        report["elapsed_s"] = w.last_result.elapsed_s
        report["log"] = w.log_view.toPlainText()
        w.clear_results()
        report["cleared"] = [w.stage_label.text(), w.elapsed_label.isVisible()]
        app.quit()

    QTimer.singleShot(0, start)
    QTimer.singleShot(180_000, lambda: app.exit(3))   # watchdog: never hang CI
    code = app.exec()
    print("REPORT", json.dumps(report), flush=True)
    sys.exit(code)
""")


def test_the_status_bar_follows_the_run():
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT],
                          capture_output=True, text=True, timeout=300, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    assert report["in_status_bar"]
    assert report["before"] == ["", False]
    assert report["started"] == ["Starting...", True]

    stages = report["stages"]
    assert stages[0] == "Building the truth..."
    assert "Trial 0/20" in stages and "Trial 20/20" in stages
    assert "Drawing the plots (1/7)..." in stages
    # The covariance stage shows whenever the log says the analysis runs or
    # is waited for (a parallel run may finish it during the trials).
    for stage, logged in (("Covariance analysis...", "Running the covariance analysis..."),
                          ("Waiting for the covariance analysis...",
                           "Waiting for the covariance analysis...")):
        assert (stage in stages) == (logged in report["log"])
    assert report["clocks"][0] == "0:00"
    assert all(re.fullmatch(r"\d+:\d\d", c) for c in report["clocks"])

    assert report["done"] == [f"Finished in {report['elapsed_s']:.1f} s", False]
    trial_lines = re.findall(r"^Trial (\d+)/20 complete$", report["log"], re.M)
    assert trial_lines == [str(k) for k in range(2, 21, 2)]
    assert report["cleared"] == ["", False]
