"""Closing the window during a run stops the run and exits cleanly (#10, #297).

The window tests start the app offscreen in a subprocess, so the exit code
and Qt's warnings can be checked. A test that fails shows the session's log,
so a crash leaves the last step the app reached. All tests are skipped without PySide6.
"""

import os
import subprocess
import sys
import textwrap

import pytest

pytest.importorskip("PySide6.QtWebEngineWidgets")

from ins_sim.gui.workers import SimulationWorker  # noqa: E402

# Starts a 100-trial run at dt = 1 s and closes the window 1.5 s later. The
# run is long enough (about 10 s) that every close attempt lands during it,
# even on a fast machine; it stays serial (under PARALLEL_MIN_SAMPLES), and a
# confirmed close stops it after the current trial. ANSWERS lists the
# replies to the "Stop it and quit?" question, one per close attempt; a
# refusal is followed by another close.
_SCRIPT = textwrap.dedent("""
    import sys
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow
    from ins_sim.gui.startup import start_log

    start_log([sys.argv[1]])
    answers = {answers!r}
    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    asked = []

    def confirm():
        asked.append(answers[len(asked)])
        if not asked[-1]:
            QTimer.singleShot(500, w.close)          # try again
        return asked[-1]

    w._confirm_stop = confirm
    w.iterations_spinbox.setValue(100)
    w.dt_spinbox.setValue(1.0)
    QTimer.singleShot(0, w.run_button.click)
    QTimer.singleShot(1500, w.close)
    QTimer.singleShot(60_000, lambda: app.exit(3))   # watchdog: never hang CI
    code = app.exec()
    print("asked", len(asked), "result", w.last_result is not None, flush=True)
    sys.exit(code)
""")


# Ends 300 runs that do nothing, one after another, then checks that the
# window did not leave the worker to be deleted in its own thread.
_SHORT_RUNS_SCRIPT = textwrap.dedent("""
    import sys
    import time
    import shiboken6
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow
    from ins_sim.gui.startup import start_log
    from ins_sim.gui.workers import SimulationWorker

    class Worker(SimulationWorker):
        def run(self):
            self.simulation_cancelled.emit(None)

    start_log([sys.argv[1]])
    app = QApplication(sys.argv)
    w = MainWindow()
    runs = 0

    def next_run():
        global runs
        if w.is_running():
            return
        if runs == 300:
            app.quit()
            return
        runs += 1
        w._start_worker(Worker({}))

    timer = QTimer()
    timer.timeout.connect(next_run)
    timer.start(0)
    QTimer.singleShot(90_000, lambda: app.exit(3))   # watchdog: never hang CI
    code = app.exec()
    timer.stop()
    if code != 0:
        sys.exit(code)                               # a run stalled

    last = Worker({})
    w._start_worker(last)
    deadline = time.monotonic() + 15
    while w.is_running():
        if time.monotonic() > deadline:
            sys.exit(4)
        app.processEvents()
    print("runs", runs, "worker alive", shiboken6.isValid(last), flush=True)
    sys.exit(code)
""")


def _run_script(script, folder):
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", script, str(folder)],
                          capture_output=True, text=True, timeout=120, env=env)
    log = "".join(f.read_text(encoding="utf-8") for f in folder.glob("*.log"))
    assert proc.returncode == 0, (
        f"exit code {proc.returncode:#x}\n{proc.stderr}\nThe session's log:\n{log}")
    return proc


def _run_app(answers, folder):
    return _run_script(_SCRIPT.format(answers=answers), folder)


def test_close_during_run_stops_and_exits_cleanly(tmp_path):
    proc = _run_app([True], tmp_path)
    assert "QThread" not in proc.stderr
    assert "asked 1 result False" in proc.stdout


def test_refusing_keeps_the_window_open(tmp_path):
    proc = _run_app([False, True], tmp_path)
    assert "asked 2 result False" in proc.stdout


def test_the_worker_is_deleted_once_when_its_thread_ends(tmp_path):
    proc = _run_script(_SHORT_RUNS_SCRIPT, tmp_path)
    assert "runs 300 worker alive True" in proc.stdout


def test_cancel_requested_before_run_emits_cancelled():
    from ins_sim.config import default_trajectory_path

    worker = SimulationWorker({"trajectory_path": str(default_trajectory_path()),
                               "dt_s": 1.0, "n_iterations": 2})
    events = []
    worker.simulation_cancelled.connect(lambda: events.append("cancelled"))
    worker.simulation_finished.connect(lambda _r: events.append("finished"))
    worker.error_occurred.connect(events.append)
    worker.request_cancel()
    worker.run()
    assert events == ["cancelled"]
