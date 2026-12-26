"""Tests for the session log file (ins_sim.gui.session_log). Qt-free."""

import faulthandler
import logging
import subprocess
import sys
import threading
from pathlib import Path

import pytest

from ins_sim.gui import paths, session_log


@pytest.fixture
def start(monkeypatch):
    """`session_log.start`, closing the logs when the test ends."""
    # pytest has its own faulthandler, which these tests must not replace.
    monkeypatch.setattr(faulthandler, "enable", lambda *a, **k: None)
    monkeypatch.setattr(faulthandler, "disable", lambda: None)
    logs = []

    def start_log(*args, **kwargs):
        log = session_log.start(*args, **kwargs)
        if log is not None:
            logs.append(log)
        return log

    yield start_log
    for log in reversed(logs):
        log.close()


def _old_logs(folder: Path, n: int) -> list[Path]:
    files = [folder / f"ins_sim_2026-01-{day:02d}_120000.log" for day in range(1, n + 1)]
    for file in files:
        file.write_text("old\n", encoding="utf-8")
    return files


def test_lines_are_in_the_file_at_once(tmp_path, start):
    log = start([tmp_path / "logs"], ["ins_sim 1.2.3"])
    logging.getLogger("ins_sim.anything").info("a step")

    lines = log.path.read_text(encoding="utf-8").splitlines()

    assert lines[0].endswith("INFO     ins_sim.gui.session_log: ins_sim 1.2.3")
    assert lines[1].endswith("INFO     ins_sim.anything: a step")


def test_the_home_folder_is_written_as_a_tilde(tmp_path, start, monkeypatch):
    home = tmp_path / "José Ana"
    home.mkdir()
    monkeypatch.setattr(Path, "home", lambda: home)
    log = start([tmp_path / "logs"])
    file = home / "missions" / "a.yaml"

    logging.info("not logged: the root logger's level is WARNING")
    logger = logging.getLogger("ins_sim")
    logger.info("plain %s", file)
    logger.info("quoted %r", str(file))
    logger.info("url %s", file.as_uri())
    logger.info("other %s", tmp_path / "José Anabel")
    try:
        open(file)
    except OSError:
        logger.exception("traceback")

    text = log.path.read_text(encoding="utf-8")
    assert text.count("~") == 4
    assert "José Anabel" in text
    assert "not logged" not in text
    assert "José Ana" not in text.replace("José Anabel", "")
    assert "Jos%C3%A9" not in text


def test_only_the_last_ten_logs_are_kept(tmp_path, start):
    old = _old_logs(tmp_path, 14)
    other = tmp_path / "ins_sim_notes.log"
    other.write_text("mine", encoding="utf-8")

    log = start([tmp_path])

    assert set(tmp_path.iterdir()) == {log.path, other, *old[-9:]}


def test_a_running_sessions_log_is_never_deleted(tmp_path, start, monkeypatch):
    monkeypatch.setattr(session_log.time, "strftime",
                        lambda _format: "ins_sim_2025-01-01_120000")
    running = start([tmp_path])
    monkeypatch.undo()
    monkeypatch.setattr(faulthandler, "enable", lambda *a, **k: None)
    monkeypatch.setattr(faulthandler, "disable", lambda: None)
    old = _old_logs(tmp_path, 12)

    log = start([tmp_path])

    assert set(tmp_path.iterdir()) == {running.path, log.path, *old[-9:]}


def test_find_crashed_looks_at_the_newest_finished_log(tmp_path, start):
    assert session_log.find_crashed(tmp_path / "missing") is None
    assert session_log.find_crashed(tmp_path) is None
    older, newest = _old_logs(tmp_path, 2)               # neither closed cleanly
    assert session_log.find_crashed(tmp_path) == newest

    log = start([tmp_path])
    assert log.crashed == newest
    assert session_log.find_crashed(tmp_path) == newest  # log is still running

    session_log.mark_reported(newest)
    assert session_log.find_crashed(tmp_path) is None    # and older is old news


def test_a_log_is_clean_only_if_it_ends_with_the_line(tmp_path):
    (file,) = _old_logs(tmp_path, 1)
    line = f"2026-01-01 12:00:00.000 INFO     x: {session_log.CLEAN_END}\n"
    trials = "".join(f"2026-01-01 11:59:00.000 INFO     x: Trial {n}/100 complete\n"
                     for n in range(1, 101))
    file.write_text(trials + line, encoding="utf-8")
    assert session_log.find_crashed(tmp_path) is None
    file.write_text(line + "Windows fatal exception: access violation\n", encoding="utf-8")
    assert session_log.find_crashed(tmp_path) == file
    file.write_text("", encoding="utf-8")                # killed at once
    assert session_log.find_crashed(tmp_path) == file


def test_a_clean_end_stays_last_while_closing_at_log_off(tmp_path, start):
    log = start([tmp_path / "logs"])
    logger = logging.getLogger("ins_sim.anything")

    def last_line_after(message: str) -> str:
        logger.info(message)
        return log.path.read_text(encoding="utf-8").splitlines()[-1].split(": ")[-1]

    log.set_closing(True)
    assert last_line_after("closing, no log-off") == "closing, no log-off"
    log.set_closing(False)
    log.log_off()
    assert last_line_after("log-off cancelled") == "log-off cancelled"
    log.set_closing(True)
    assert last_line_after("closing") == session_log.CLEAN_END
    log.set_closing(False)
    assert last_line_after("stays open") == "stays open"


def test_two_sessions_in_the_same_second_get_their_own_file(tmp_path, start, monkeypatch):
    monkeypatch.setattr(session_log.time, "strftime",
                        lambda _format: "ins_sim_2026-01-01_120000")
    names = [start([tmp_path]).path.name for _ in range(2)]
    assert names == ["ins_sim_2026-01-01_120000.log", "ins_sim_2026-01-01_120000_2.log"]


def test_the_next_folder_is_used_when_the_first_cannot_be_written(tmp_path, start):
    blocked = tmp_path / "blocked"
    blocked.write_text("a file, so no folder can be made here", encoding="utf-8")

    log = start([blocked / "logs", tmp_path / "home"])

    assert log.path.parent == tmp_path / "home"
    assert start([blocked / "logs"]) is None


def test_log_dirs_are_beside_the_app_then_in_the_home_folder(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(Path, "home", lambda: tmp_path / "home")
    assert paths.log_dirs() == [tmp_path / "logs", tmp_path / "home" / "ins_sim" / "logs"]
    assert list(tmp_path.iterdir()) == []


def test_log_dirs_without_a_home_folder(tmp_path, monkeypatch):
    def no_home():
        raise RuntimeError("Could not determine home directory.")

    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(Path, "home", no_home)
    assert paths.log_dirs() == [tmp_path / "logs"]


@pytest.mark.filterwarnings("ignore::pytest.PytestUnhandledThreadExceptionWarning")
def test_an_uncaught_exception_in_a_thread_is_logged(tmp_path, start):
    log = start([tmp_path])
    thread = threading.Thread(target=lambda: 1 / 0, name="helper")
    thread.start()
    thread.join()

    text = log.path.read_text(encoding="utf-8")
    assert "Uncaught exception in thread helper" in text
    assert "ZeroDivisionError" in text


def _run(script: str, folder: Path) -> tuple[int, str]:
    proc = subprocess.run([sys.executable, "-c", script, str(folder)],
                          capture_output=True, text=True, timeout=60)
    (file,) = folder.iterdir()
    return proc.returncode, file.read_text(encoding="utf-8")


def test_an_uncaught_exception_is_logged_without_a_console(tmp_path):
    code, text = _run(
        "import sys; from ins_sim.gui import session_log\n"
        "sys.stdout = sys.stderr = None       # as in the packaged Windows app\n"
        "session_log.start([sys.argv[1]])\n"
        "raise ValueError('on purpose')\n", tmp_path)
    assert code == 1
    assert "Uncaught exception\nTraceback" in text
    assert text.count("ValueError: on purpose") == 1


def test_an_uncaught_exception_is_logged_once_and_not_kept(tmp_path):
    # In a process of its own, because pytest keeps every log record.
    code, text = _run(
        "import gc, sys, weakref; from ins_sim.gui import session_log\n"
        "class Big: pass                       # stands for a run's arrays\n"
        "def failing():\n"
        "    global kept\n"
        "    big = Big(); kept = weakref.ref(big)\n"
        "    raise ValueError('on purpose')\n"
        "log = session_log.start([sys.argv[1]])\n"
        "try: failing()\n"
        "except ValueError as error: log.uncaught(error); log.uncaught(error)\n"
        "gc.collect()\n"
        "sys.exit(0 if kept() is None else 5)\n", tmp_path)
    assert code == 0
    assert text.count("Uncaught exception") == 1


def test_a_fatal_error_leaves_the_last_step_and_the_stack(tmp_path):
    code, text = _run(
        "import faulthandler, logging, sys; from ins_sim.gui import session_log\n"
        "session_log.start([sys.argv[1]])\n"
        "logging.getLogger('ins_sim').info('the last step')\n"
        "def crashing(): faulthandler._sigsegv()\n"
        "crashing()\n", tmp_path)
    assert code != 0
    last_step, crash = text.split("the last step\n")
    assert last_step and "in crashing" in crash
