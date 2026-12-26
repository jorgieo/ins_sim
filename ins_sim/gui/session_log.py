"""One log file per app session, for finding out what went wrong (#294).

`start` opens a new file in the ``logs`` folder and sends Python's
``logging`` to it: whatever the app logs, and every uncaught exception. The
file is flushed after each line, so after a crash it ends with the last
step the app reached, and `faulthandler` adds the Python stack of most
fatal errors. Some end the process before any handler runs, such as a
Windows fail-fast (0xC0000409): those leave only the last step.

A log that doesn't end with the line `CLEAN_END` belongs to a session that
crashed or was killed, which the next session tells the user (#295).

Only the app's own start-up calls `start`. Without it, as in tests and the
trials' worker processes, no file is written.

Qt-free, so it is collected and tested without PySide6.
"""

import faulthandler
import logging
import re
import sys
import threading
import time
from collections.abc import Iterable
from pathlib import Path
from urllib.parse import quote

from ins_sim.gui.session_dir import _try_lock, _unlock

#: The number of log files kept, the current session's included.
KEEP = 10

#: The last line of a session that quit normally.
CLEAN_END = "Closed cleanly"
#: The line added to a crashed session's log once the user has been told.
REPORTED = "This session ended unexpectedly; the next one has said so"

_NAME = re.compile(r"ins_sim_\d{4}-\d\d-\d\d_\d{6}(_\d+)?\.log")
#: The byte each session locks in its file, far past the end: on Windows a
#: locked byte can't be read, and the log should open in any editor.
_LOCK_OFFSET = 1 << 30

_logger = logging.getLogger(__name__)


class _Handler(logging.StreamHandler):
    """Writes the log's lines, and keeps `CLEAN_END` last while `ending`."""

    ending = False

    def emit(self, record: logging.LogRecord) -> None:
        super().emit(record)
        if self.ending and record.getMessage() != CLEAN_END:
            super().emit(logging.LogRecord(
                __name__, logging.INFO, __file__, 0, CLEAN_END, None, None))


class SessionLog:
    """The running session's log file; made by `start`.

    Attributes:
        path (pathlib.Path): The file.
        crashed (pathlib.Path | None): The log of the session before this
            one, if that ended unexpectedly and the user hasn't been told.
    """

    def __init__(self, folder: Path):
        """Creates the file and starts logging to it.

        Raises:
            OSError: When the file can't be created or locked.
        """
        folder.mkdir(parents=True, exist_ok=True)
        self.crashed = find_crashed(folder)
        self.path = _create_file(folder)
        # Appending, so that lines and faulthandler's own writes to the file
        # never overwrite each other.
        self._stream = open(self.path, "a", encoding="utf-8",
                            errors="backslashreplace", newline="\n")
        self._lock = open(self.path, "rb")
        if not _try_lock(self._lock, _LOCK_OFFSET):    # pragma: no cover - new file
            self._lock.close()
            self._stream.close()
            raise OSError(f"could not lock {self.path}")

        self._handler = _Handler(self._stream)   # flushes each line
        self._handler.setFormatter(_Formatter())
        logging.getLogger().addHandler(self._handler)
        self._app_logger = logging.getLogger("ins_sim")
        self._old_level = self._app_logger.level
        self._app_logger.setLevel(logging.INFO)

        self._logging_off = self._closing = False

        self._old_hook, sys.excepthook = sys.excepthook, self._excepthook
        self._old_thread_hook, threading.excepthook = (
            threading.excepthook, self._thread_excepthook)
        # On Windows this also reports some errors that the program goes on
        # to handle, so a "Windows fatal exception" mid-file may be harmless.
        faulthandler.enable(self._stream, all_threads=True)

    def log_off(self) -> None:
        """Marks a clean end: the user is logging off or shutting down.

        The system may end the app at any moment from now on.
        """
        _logger.info(CLEAN_END)
        self._logging_off = True
        self._update_handler()

    def set_closing(self, closing: bool) -> None:
        """Says that the window is closing, or that it stays open after all."""
        self._closing = closing
        self._update_handler()

    def _update_handler(self) -> None:
        # Not at log-off alone: the user may cancel that, without the app
        # being told, and a later crash must not look like a clean end.
        self._handler.ending = self._logging_off and self._closing

    def uncaught(self, error: BaseException, where: str = "") -> None:
        """Logs an exception that nothing handled, once."""
        # Marked on the error itself: keeping a reference to it would keep its
        # frames, and a run's arrays with them, in memory.
        if getattr(error, "_in_session_log", False):
            return
        error._in_session_log = True
        _logger.critical("Uncaught exception%s", where,
                         exc_info=(type(error), error, error.__traceback__))

    def _excepthook(self, kind, error, traceback) -> None:
        self.uncaught(error if error is not None else kind())
        self._old_hook(kind, error, traceback)

    def _thread_excepthook(self, args) -> None:
        if args.exc_type is not SystemExit:
            name = args.thread.name if args.thread is not None else "unknown"
            self.uncaught(args.exc_value if args.exc_value is not None
                          else args.exc_type(), f" in thread {name}")
        self._old_thread_hook(args)

    def close(self) -> None:
        """Stops logging and puts everything back as it was.

        The app never calls it: the log stays open until the process ends,
        to record a crash on the way out. It is for tests.
        """
        faulthandler.disable()
        sys.excepthook = self._old_hook
        threading.excepthook = self._old_thread_hook
        self._app_logger.setLevel(self._old_level)
        logging.getLogger().removeHandler(self._handler)
        self._lock.close()                       # releases the lock
        self._stream.close()


def start(folders: Iterable[Path], header: Iterable[str] = ()) -> SessionLog | None:
    """Starts the session's log in the first folder that can be written.

    Then deletes the oldest logs in that folder, down to `KEEP`.

    Args:
        folders: The folders to try, in order; created if missing.
        header: The first lines to log, such as the versions.

    Returns:
        SessionLog | None: The log, or None when no folder can be written.
    """
    for folder in folders:
        try:
            log = SessionLog(Path(folder))
        except OSError:
            continue
        for line in header:
            _logger.info("%s", line)
        remove_old(log.path.parent)
        return log
    return None


def _logs(folder: Path) -> list[Path]:
    """The session logs in a folder, newest first.

    Raises:
        OSError: When the folder can't be read.
    """
    return sorted((p for p in folder.iterdir() if _NAME.fullmatch(p.name)),
                  key=_age_order, reverse=True)


def _is_running(fh) -> bool:
    """Whether the session that writes this open log file is still running."""
    if not _try_lock(fh, _LOCK_OFFSET):
        return True
    # Closing the file would release the lock too, but Windows may take a
    # moment, in which the log would seem to belong to a running session.
    _unlock(fh, _LOCK_OFFSET)
    return False


def find_crashed(folder: Path) -> Path | None:
    """The newest finished log in a folder, if its session crashed.

    Skips the logs of sessions that are still running. Only the newest is
    looked at: an older crash is old news.

    Returns:
        pathlib.Path | None: The log, or None when the last session quit
            normally, when its crash was already reported, or when there is
            no finished log.
    """
    try:
        for path in _logs(folder):
            with open(path, "rb") as fh:
                if _is_running(fh):
                    continue
                fh.seek(max(path.stat().st_size - 1000, 0))
                end = fh.read().decode("utf-8", errors="replace").rstrip()
            return None if end.endswith((CLEAN_END, REPORTED)) else path
    except OSError:
        pass
    return None


def mark_reported(path: Path) -> None:
    """Notes in a crashed session's log that the user has been told."""
    try:
        with open(path, "a", encoding="utf-8", newline="\n") as fh:
            fh.write(f"\n{REPORTED}\n")
    except OSError:                              # told again next time
        pass


def remove_old(folder: Path, keep: int = KEEP) -> list[Path]:
    """Deletes all but the newest logs in a folder.

    Skips the logs of sessions that are still running, and any file that
    isn't named like a log. Errors are skipped, so start-up never fails here.

    Returns:
        list[pathlib.Path]: The files deleted.
    """
    removed = []
    try:
        logs = _logs(folder)
    except OSError:
        return removed
    for path in logs[keep:]:
        try:
            with open(path, "rb") as fh:
                if _is_running(fh):
                    continue
            path.unlink()
        except OSError:
            continue
        removed.append(path)
    return removed


def _age_order(path: Path) -> tuple[str, int]:
    """Sorts log files by the time in their name, then by their number."""
    _, _, date, clock, *number = path.stem.split("_")
    return f"{date}_{clock}", int(number[0]) if number else 1


def _create_file(folder: Path) -> Path:
    """A new, empty file named after the time, numbered if the name is taken."""
    stem = time.strftime("ins_sim_%Y-%m-%d_%H%M%S")
    number = 1
    while True:
        path = folder / (f"{stem}.log" if number == 1 else f"{stem}_{number}.log")
        try:
            open(path, "x").close()
        except FileExistsError:
            number += 1
            continue
        return path


class _Formatter(logging.Formatter):
    """``time level logger: message``, with the home folder written as ``~``."""

    def __init__(self) -> None:
        super().__init__("%(asctime)s.%(msecs)03d %(levelname)-8s %(name)s: %(message)s",
                         datefmt="%Y-%m-%d %H:%M:%S")
        self._home = _home_pattern()

    def format(self, record: logging.LogRecord) -> str:
        text = super().format(record)
        return text if self._home is None else self._home.sub("~", text)


def _home_pattern() -> re.Pattern | None:
    """Matches the home folder in each way a log line may spell it."""
    try:
        home = str(Path.home())
    except RuntimeError:                         # no home folder is set
        return None
    if len(Path(home).parts) < 2:                # "/" would match every path
        return None
    spellings = set()
    for path in {home, _short_path(home)}:
        posix = path.replace("\\", "/")
        spellings |= {path, posix, quote(posix, safe="/:"),
                      path.replace("\\", "\\\\")}      # as repr() writes it
    longest_first = sorted(spellings, key=len, reverse=True)
    return re.compile("(?:" + "|".join(map(re.escape, longest_first)) + r")(?!\w)",
                      re.IGNORECASE if sys.platform == "win32" else 0)


def _short_path(path: str) -> str:
    """The 8.3 form of a Windows path (``C:\\Users\\JOHNSM~1``), or path itself.

    Windows often writes the temp folder that way.
    """
    if sys.platform != "win32":
        return path
    import ctypes

    buffer = ctypes.create_unicode_buffer(1024)
    n = ctypes.windll.kernel32.GetShortPathNameW(path, buffer, len(buffer))
    return buffer.value if 0 < n < len(buffer) else path
