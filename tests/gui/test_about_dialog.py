"""Help > About opens the About dialog (#27).

Runs offscreen in a subprocess. Skipped without PySide6.
"""

import json
import os
import subprocess
import sys
import textwrap

import pytest

pytest.importorskip("PySide6.QtWebEngineWidgets")

_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication, QLabel, QPlainTextEdit
    from ins_sim.gui import about_dialog
    from ins_sim.gui.main_window import MainWindow

    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    report = {"menus": [a.text() for a in w.menuBar().actions()], "about": w.about_action.text()}

    def inspect():
        d = app.activeModalWidget()
        report["title"] = d.windowTitle()
        report["labels"] = " ".join(l.text() for l in d.findChildren(QLabel))
        report["notices"] = d.findChild(QPlainTextEdit).toPlainText()[:2000]
        d.reject()

    QTimer.singleShot(0, inspect)
    w.about_action.trigger()
    print("REPORT", json.dumps(report), flush=True)
""")


def test_help_about_shows_versions_links_and_notices():
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT],
                          capture_output=True, text=True, timeout=120, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    assert report["menus"][-1] == "&Help"
    assert report["about"] == "&About…"
    assert report["title"] == "About INS Monte Carlo Simulator"
    for name in ("ins_sim", "Python", "PySide6", "Qt", "NumPy", "SciPy", "Plotly",
                 "Documentation", "Source repository"):
        assert name in report["labels"], name
    assert "PySide6" in report["notices"]
