"""Problems show in a message bar above the results, not a modal box (#23).

The app runs offscreen in a subprocess, from a temp folder holding a
broken copy of the packaged mission. Skipped without PySide6.
"""

import json
import os
import re
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from ins_sim.config import default_trajectory_path

pytest.importorskip("PySide6.QtWebEngineWidgets")

_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow

    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    bar = w.message_bar
    report = {}

    def state():
        return {"shown": not bar.isHidden(), "text": bar.text.text(),
                "running": w.is_running(), "log": w.log_view.toPlainText()}

    combo = w.file_selector._combo
    combo.setCurrentIndex(combo.findText("broken.yaml"))
    w.run_button.click()
    report["broken"] = state()
    bar.close_button.click()
    report["dismissed"] = state()

    w._on_error("RuntimeError: boom")
    report["worker_error"] = state()

    w.file_selector.reset()
    w.iterations_spinbox.setValue(2)
    w.dt_spinbox.setValue(5.0)
    w.run_button.click()
    report["good_started"] = state()

    def poll():
        if w.is_running():
            return QTimer.singleShot(100, poll)
        report["good_done"] = state()
        app.quit()

    QTimer.singleShot(100, poll)
    QTimer.singleShot(90_000, lambda: app.exit(3))   # watchdog: never hang CI
    code = app.exec()
    print("REPORT", json.dumps(report), flush=True)
    sys.exit(code)
""")


def test_problems_show_in_the_message_bar(tmp_path):
    mission = Path(default_trajectory_path()).read_text(encoding="utf-8")
    broken = re.sub(r"(type:\s+climb[\s\S]*?)speed_kt", r"\1speed_kts", mission, count=1)
    (tmp_path / "trajectories").mkdir()
    (tmp_path / "trajectories" / "broken.yaml").write_text(broken, encoding="utf-8")

    repo = Path(__file__).resolve().parents[2]
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen",
           "PYTHONPATH": os.pathsep.join([str(repo), os.environ.get("PYTHONPATH", "")])}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT], cwd=tmp_path,
                          capture_output=True, text=True, timeout=180, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    # The check before the run finds the problem; the run doesn't start.
    broken_state = report["broken"]
    assert broken_state["shown"] and not broken_state["running"]
    assert re.fullmatch(r"broken\.yaml, line \d+: phase 3 \(climb\) has no `speed_kt` "
                        r"\(is `speed_kts` a misspelling of it\?\)", broken_state["text"])
    assert f"Error: {broken_state['text']}" in broken_state["log"]
    assert report["dismissed"]["shown"] is False

    # A failure inside a run uses the same bar.
    assert report["worker_error"]["shown"]
    assert report["worker_error"]["text"] == "The run failed: RuntimeError: boom"

    # A good run hides it.
    assert report["good_started"]["shown"] is False
    assert report["good_started"]["running"] is True
    assert report["good_done"]["shown"] is False
