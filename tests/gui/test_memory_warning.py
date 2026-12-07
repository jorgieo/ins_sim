"""The window asks before a run that needs too much memory (#17).

The app runs offscreen in a subprocess, with the question answered by the
test. Skipped without PySide6.
"""

import json
import os
import subprocess
import sys
import textwrap

import pytest

from ins_sim.gui import memory

pytest.importorskip("PySide6.QtWebEngineWidgets")

_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui import memory
    from ins_sim.gui.main_window import MainWindow

    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    asked = []
    w._confirm_memory = lambda needed, total: asked.append([needed, total]) or False
    report = {"total": memory.physical_memory()}

    w.run_button.click()                         # the defaults: no question
    report["default"] = {"asked": list(asked), "running": w.is_running()}
    w.cancel_run()
    while w.is_running():
        app.processEvents()

    w.iterations_spinbox.setValue(1000)
    w.dt_spinbox.setValue(0.01)
    w.run_button.click()                         # about 58 GB: asked, declined
    report["large"] = {"asked": asked, "running": w.is_running(),
                       "result": w.last_result is not None}
    print("REPORT", json.dumps(report), flush=True)
""")


def test_a_large_run_asks_first_and_can_be_declined():
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT],
                          capture_output=True, text=True, timeout=180, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    assert report["default"] == {"asked": [], "running": True}

    large = report["large"]
    if report["total"] is None or 57.5e9 <= memory.CONFIRM_ABOVE * report["total"]:
        pytest.skip("this computer has enough memory for a 58 GB run")
    [[needed, total]] = large["asked"]
    assert needed / 1e9 == pytest.approx(57.5, rel=0.01)
    assert total == report["total"]
    assert large["running"] is False and large["result"] is False
