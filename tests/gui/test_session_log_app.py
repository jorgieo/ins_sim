"""What a session of the app writes to its log file (#294).

Each test starts the app as a user does, through `startup.main`, offscreen
in a subprocess. The app folder, the home folder and the settings are all
in a temp folder. Skipped without PySide6.
"""

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

pytest.importorskip("PySide6.QtWebEngineWidgets")

# Runs SETUP on the window once it is open, then the event loop.
_SCRIPT = textwrap.dedent("""
    import sys
    from PySide6.QtCore import QSettings, QTimer, qWarning
    QSettings.setPath(QSettings.Format.IniFormat, QSettings.Scope.UserScope, sys.argv[1])
    from ins_sim.gui import startup

    real_start, real_start_log = startup.start, startup.start_log

    def start_log(folders):
        startup.session_log_for_test = real_start_log(folders)
        return startup.session_log_for_test

    def start(argv):
        app, w = real_start(argv[:1])
        w.iterations_spinbox.setValue(3)
        w.dt_spinbox.setValue(1.0)
        QTimer.singleShot(100_000, lambda: app.exit(3))   # never hang CI
        setup(app, w)
        return app, w

    startup.start, startup.start_log = start, start_log

    def setup(app, w):
    {setup}

    startup.main()
""")


def _logs(tmp_path: Path) -> list[Path]:
    return sorted([*tmp_path.glob("app/logs/*.log"),
                   *tmp_path.glob("home/ins_sim/logs/*.log")])


def _run(tmp_path: Path, setup: str) -> subprocess.CompletedProcess:
    """Runs one session in tmp_path/app."""
    app, home = tmp_path / "app", tmp_path / "home"
    app.mkdir(exist_ok=True)
    home.mkdir(exist_ok=True)
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen",
           "HOME": str(home), "USERPROFILE": str(home),
           "PYTHONPATH": str(Path(__file__).parents[2])}
    script = _SCRIPT.replace("{setup}", textwrap.indent(textwrap.dedent(setup), "    "))
    return subprocess.run([sys.executable, "-c", script, str(tmp_path / "settings")],
                          capture_output=True, text=True, timeout=120, env=env, cwd=app)


def _session(tmp_path: Path, setup: str) -> tuple[subprocess.CompletedProcess, str]:
    """Runs one session in tmp_path/app; returns its process and its log."""
    before = _logs(tmp_path)
    proc = _run(tmp_path, setup)
    new = [p for p in _logs(tmp_path) if p not in before]
    assert len(new) == 1, proc.stderr
    return proc, new[0].read_text(encoding="utf-8")


def _in_order(text: str, *parts: str) -> None:
    position = 0
    for part in parts:
        found = text.find(part, position)
        assert found >= 0, f"{part!r} is missing or out of order in:\n{text}"
        position = found + len(part)


def test_a_session_logs_the_versions_the_settings_and_the_panel(tmp_path):
    proc, text = _session(tmp_path, """
        def finished(result):
            print("PANEL", w.log_view.toPlainText().replace(chr(10), "|"), flush=True)
        qWarning("a warning from Qt")
        def slot(): raise RuntimeError("in a slot")
        QTimer.singleShot(0, slot)
        w.run_button.click()
        w._worker.simulation_finished.connect(finished)
        w._thread.finished.connect(lambda: QTimer.singleShot(0, w.close))
    """)
    assert proc.returncode == 0, proc.stderr
    _in_order(text, "ins_sim ", "Python ", "Qt ", "kernel ", "a warning from Qt",
              "The window is open")
    assert "a warning from Qt" in proc.stderr
    assert "RuntimeError: in a slot" in text
    _in_order(text, "Run settings: ", "bqn_departure.yaml", "imu_spec.yaml",
              "n_iterations=3",
              "dt_s=1.0", "seed=42", "The run finished", "The worker thread ended",
              "Closing the window", "exit code 0")
    assert text.endswith("Closed cleanly\n")
    panel = next(l for l in proc.stdout.splitlines() if l.startswith("PANEL "))
    lines = panel.removeprefix("PANEL ").split("|")
    assert len(lines) > 5
    for line in lines:
        assert text.count(f": {line}\n") == 1


def test_a_failed_run_logs_its_traceback_and_shows_the_short_message(tmp_path):
    proc, text = _session(tmp_path, """
        from ins_sim.gui import workers
        def failing(*args, **kwargs): raise ZeroDivisionError("on purpose")
        workers.build_trajectory = failing
        w.run_button.click()
        def done():
            print("PANEL", w.log_view.toPlainText().replace(chr(10), "|"), flush=True)
            w.close()
        w._thread.finished.connect(lambda: QTimer.singleShot(0, done))
    """)
    assert proc.returncode == 0, proc.stderr
    _in_order(text, "ERROR    ins_sim.gui.workers: The run failed\nTraceback", "in failing",
              "ZeroDivisionError: on purpose",
              "Error: The run failed: ZeroDivisionError: on purpose")
    assert "Error: The run failed: ZeroDivisionError: on purpose" in proc.stdout
    assert "Traceback" not in proc.stdout


def test_closing_during_a_run_logs_each_step(tmp_path):
    proc, text = _session(tmp_path, """
        w._confirm_stop = lambda: True
        w.iterations_spinbox.setValue(100)
        w.run_button.click()
        QTimer.singleShot(1500, w.close)
    """)
    assert proc.returncode == 0, proc.stderr
    _in_order(text, "Starting the worker thread", "Asked to close the window during a run",
              "Stopping the simulation", "Cancelling after the current trial",
              "The run stopped", "The worker thread ended", "Closing the window",
              "exit code 0")


def test_a_log_off_during_a_run_is_a_clean_end_at_every_step(tmp_path):
    # Windows may end the app while it asks about the run. The log is read
    # there, and again after the user says no, which is no longer an end.
    proc, _text = _session(tmp_path, """
        log = startup.session_log_for_test
        def last():
            return log.path.read_text(encoding="utf-8").splitlines()[-1].split(": ")[-1]
        answers = [False, True]
        def confirm():
            print("ASKED", last(), flush=True)
            return answers.pop(0)
        w._confirm_stop = confirm
        w.iterations_spinbox.setValue(100)
        w.run_button.click()
        def log_off():
            log.log_off()
            w.close()
            print("KEPT", last(), flush=True)
            w.close()
            print("STOPPING", last(), flush=True)
        QTimer.singleShot(1500, log_off)
    """)
    assert proc.returncode == 0, proc.stderr
    lines = [l for l in proc.stdout.splitlines() if l.startswith(("ASKED", "KEPT", "STOP"))]
    assert lines[0] == lines[2] == "ASKED Closed cleanly"
    assert lines[1] != "KEPT Closed cleanly"
    assert lines[3] == "STOPPING Closed cleanly"


# Chooses Help > Open logs folder once the window is up.
_OPEN_LOGS_FOLDER = """
    from PySide6.QtGui import QDesktopServices
    QDesktopServices.openUrl = (
        lambda url: print("OPENED", url.toLocalFile(), flush=True) or True)
    def choose():
        w.open_logs_action.trigger()
        w.close()
    QTimer.singleShot(500, choose)
"""


def _opened(proc: subprocess.CompletedProcess) -> Path:
    (line,) = [l for l in proc.stdout.splitlines() if l.startswith("OPENED ")]
    return Path(line.removeprefix("OPENED "))


def test_the_app_starts_when_its_folder_cannot_hold_a_log(tmp_path):
    (tmp_path / "app").mkdir()
    (tmp_path / "app" / "logs").write_text("a file in the way", encoding="utf-8")
    proc, text = _session(tmp_path, _OPEN_LOGS_FOLDER)
    assert proc.returncode == 0, proc.stderr
    assert "App folder: " in text
    logs = tmp_path / "home" / "ins_sim" / "logs"
    assert logs.is_dir()
    assert _opened(proc) == logs


def test_the_menu_opens_the_logs_folder(tmp_path):
    proc, _text = _session(tmp_path, _OPEN_LOGS_FOLDER)
    assert proc.returncode == 0, proc.stderr
    assert _opened(proc) == tmp_path / "app" / "logs"


def test_the_bar_gives_the_path_when_the_logs_folder_cannot_be_opened(tmp_path):
    proc, _text = _session(tmp_path, """
        from PySide6.QtGui import QDesktopServices
        QDesktopServices.openUrl = lambda url: False
        def choose():
            w.open_logs_action.trigger()
            print("BAR", not w.message_bar.isHidden(), w.message_bar.text.text(), flush=True)
            w.close()
        QTimer.singleShot(500, choose)
    """)
    assert proc.returncode == 0, proc.stderr
    folder = tmp_path / "app" / "logs"
    assert f"BAR True Could not open the logs folder. It is {folder}" in proc.stdout


def test_without_a_log_the_menu_item_is_disabled(tmp_path):
    for folder in (tmp_path / "app", tmp_path / "home" / "ins_sim"):
        folder.mkdir(parents=True)
        (folder / "logs").write_text("a file in the way", encoding="utf-8")
    proc = _run(tmp_path, """
        def report():
            print("ENABLED", w.open_logs_action.isEnabled(), flush=True)
            w.close()
        QTimer.singleShot(500, report)
    """)
    assert proc.returncode == 0, proc.stderr
    assert "ENABLED False" in proc.stdout


def test_a_failure_to_start_is_logged_once(tmp_path):
    proc, text = _session(tmp_path, "raise RuntimeError('cannot start')")
    assert proc.returncode == 1
    assert text.count("Uncaught exception") == 1
    assert "RuntimeError: cannot start" in text


def test_a_failed_export_logs_its_traceback(tmp_path, monkeypatch, caplog):
    from ins_sim.gui import main_window

    def failing(result, folder):
        raise OSError("disk full")

    monkeypatch.setattr(main_window, "export_run", failing)
    job = main_window._ExportJob()
    messages = []
    job.failed.connect(messages.append)
    job._run(None, str(tmp_path))

    assert messages == ["OSError: disk full"]
    assert "in failing" in caplog.text


# Reports the message bar and what its button opens, once the window is up.
_REPORT_BAR = """
    from PySide6.QtGui import QDesktopServices
    opened = []
    QDesktopServices.openUrl = lambda url: opened.append(url.toLocalFile()) or True
    def report():
        bar = w.message_bar
        if not bar.isHidden():
            bar.action_button.click()
        print("BAR", bar.text.text(), "|", *opened, flush=True)
        w.close()
    QTimer.singleShot(500, report)
"""


def _bar(tmp_path: Path) -> tuple[str, str]:
    """Starts and quits a session; returns the bar's text and the file it opened."""
    proc, _text = _session(tmp_path, _REPORT_BAR)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("BAR "))
    text, opened = line.removeprefix("BAR ").split("|")
    return text.strip(), opened.strip()


def test_the_start_after_a_kill_says_so_once_and_opens_the_log(tmp_path):
    proc, text = _session(tmp_path, """
        import os, signal
        QTimer.singleShot(300, lambda: os.kill(os.getpid(), signal.SIGTERM))
    """)
    assert proc.returncode != 0
    assert "Closed cleanly" not in text
    (killed,) = _logs(tmp_path)

    message, opened = _bar(tmp_path)
    assert message == "The last session ended unexpectedly. Its log may show why."
    assert Path(opened) == killed

    assert _bar(tmp_path) == ("", "")            # told once; the last quit was normal


def test_no_message_while_another_session_runs(tmp_path):
    from ins_sim.gui.session_dir import _try_lock
    from ins_sim.gui.session_log import _LOCK_OFFSET

    logs = tmp_path / "app" / "logs"
    logs.mkdir(parents=True)
    running = logs / "ins_sim_2026-01-01_120000.log"
    running.write_text("a running session\n", encoding="utf-8")
    with open(running, "rb") as fh:
        assert _try_lock(fh, _LOCK_OFFSET)
        assert _bar(tmp_path) == ("", "")
