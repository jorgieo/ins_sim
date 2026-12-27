"""Starts the GUI behind a splash screen (#26).

Importing the main window pulls in numpy, scipy, plotly and the simulator,
which takes several seconds, and over ten on a cold start of the packaged
app. This module needs only Qt, so it can show a splash screen first and
then import the rest in steps, updating the splash's stage text between
them. Processing events between steps keeps the splash painted, and stops
Windows from marking it "Not Responding" during a long start.
"""

import atexit
import importlib
import logging
import sys
from importlib.resources import files

from PySide6.QtCore import (QCoreApplication, QRect, QSize, QSysInfo, Qt, QtMsgType,
                            qInstallMessageHandler, qVersion)
from PySide6.QtGui import QColor, QFont, QGuiApplication, QIcon, QPainter, QPixmap
from PySide6.QtWidgets import QApplication, QWidget

from ins_sim.gui import paths, session_log
from ins_sim.gui.about_info import component_versions, version_for

_logger = logging.getLogger(__name__)

#: The start-up steps after the splash appears: the stage text shown, and
#: the modules imported meanwhile. The last step loads the main window.
IMPORT_STEPS = (
    ("Loading Qt WebEngine...", ("PySide6.QtWebEngineWidgets",)),
    ("Loading NumPy...", ("numpy",)),
    ("Loading SciPy...", ("scipy.linalg", "scipy.signal")),
    ("Loading Plotly...", ("plotly.graph_objects", "plotly.subplots")),
    ("Loading the simulator...", ("ins_sim.gui.main_window",)),
)

_SIZE = (440, 240)


def app_icon() -> QIcon:
    """Load the packaged raster icon for the window and taskbar."""
    return QIcon(str(files("ins_sim.gui").joinpath("assets/app.png")))


class Splash(QWidget):
    """A frameless window with the app's icon, name, version and stage text.

    Not a `QSplashScreen`: on Windows its ``show()`` blocks for about a
    second waiting for the window to be exposed, which delays the start by
    as much.
    """

    def __init__(self) -> None:
        super().__init__(None, Qt.WindowType.SplashScreen
                         | Qt.WindowType.FramelessWindowHint
                         | Qt.WindowType.WindowStaysOnTopHint)
        self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        self._pixmap = _splash_pixmap()
        self._message = ""
        self.setFixedSize(*_SIZE)
        screen = QGuiApplication.primaryScreen()
        if screen is not None:
            self.move(screen.availableGeometry().center() - self.rect().center())

    def message(self) -> str:
        """The stage text shown along the bottom."""
        return self._message

    def show_message(self, text: str) -> None:
        """Shows the stage text and repaints at once."""
        self._message = text
        self.repaint()

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.drawPixmap(0, 0, self._pixmap)
        painter.setPen(QColor("#606060"))
        painter.drawText(self.rect().adjusted(32, 0, -32, -24),
                         Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignBottom,
                         self._message)


def _splash_pixmap() -> QPixmap:
    """The splash's background: the icon, the name and the version."""
    width, height = _SIZE
    screen = QGuiApplication.primaryScreen()
    ratio = screen.devicePixelRatio() if screen is not None else 1.0
    pixmap = QPixmap(round(width * ratio), round(height * ratio))
    pixmap.setDevicePixelRatio(ratio)
    pixmap.fill(QColor("#ffffff"))
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    painter.setPen(QColor("#c8c8c8"))
    painter.drawRect(0, 0, width - 1, height - 1)
    painter.drawPixmap(32, 40, app_icon().pixmap(QSize(112, 112), ratio))
    painter.setPen(QColor("#202020"))
    title = QFont()
    title.setPointSize(15)
    title.setBold(True)
    painter.setFont(title)
    painter.drawText(QRect(164, 56, width - 184, 60),
                     Qt.AlignmentFlag.AlignLeft | Qt.TextFlag.TextWordWrap,
                     "INS Monte Carlo Simulator")
    painter.setPen(QColor("#606060"))
    body = QFont()
    body.setPointSize(10)
    painter.setFont(body)
    painter.drawText(QRect(164, 120, width - 184, 24), Qt.AlignmentFlag.AlignLeft,
                     f"Version {version_for('ins_sim')}")
    painter.end()
    return pixmap


def _show_stage(app: QApplication, splash: Splash, text: str) -> None:
    splash.show_message(text)
    app.processEvents()


def start(argv: list[str], remember_settings: bool = True):
    """Creates the application and the main window behind a splash screen.

    Does not enter the event loop, so a caller (or a test) can inspect the
    window first.

    Args:
        argv: The command-line arguments for `QApplication`.
        remember_settings: Whether the window reads and saves the user's
            settings file; the smoke test runs without it.

    Returns:
        tuple: The `QApplication` and the shown `MainWindow`.
    """
    # Qt WebEngine loads after the application is created, behind the
    # splash: its libraries are large and slow to read on a first launch.
    # Loaded that late, it needs OpenGL contexts shared from the start.
    QCoreApplication.setAttribute(Qt.ApplicationAttribute.AA_ShareOpenGLContexts)
    app = QApplication(argv)
    app.setWindowIcon(app_icon())
    splash = Splash()
    splash.show()
    for text, modules in IMPORT_STEPS:
        _show_stage(app, splash, text)
        for name in modules:
            importlib.import_module(name)
    _show_stage(app, splash, "Building the window...")
    from ins_sim.gui.main_window import MainWindow, user_settings

    window = MainWindow(settings=user_settings() if remember_settings else None)
    window.show()
    splash.close()
    return app, window


_QT_LEVELS = {
    QtMsgType.QtDebugMsg: logging.DEBUG,
    QtMsgType.QtInfoMsg: logging.INFO,
    QtMsgType.QtWarningMsg: logging.WARNING,
    QtMsgType.QtCriticalMsg: logging.ERROR,
    QtMsgType.QtFatalMsg: logging.CRITICAL,
}


def _log_qt_message(kind, context, text: str) -> None:
    """Logs a message from Qt, and prints it as Qt would where there is a console."""
    logging.getLogger("ins_sim.qt").log(
        _QT_LEVELS.get(kind, logging.WARNING), "%s: %s", context.category, text)
    if sys.stderr is not None:
        print(text, file=sys.stderr)


def start_log(folders) -> session_log.SessionLog | None:
    """Starts the session's log, with the versions and Qt's messages in it.

    Args:
        folders: The folders to try, in order.

    Returns:
        SessionLog | None: The log, or None when no folder can be written.
    """
    versions = ", ".join(f"{name} {version}"
                         for name, version in component_versions(qVersion()))
    log = session_log.start(folders, (
        versions,
        f"{QSysInfo.prettyProductName()} (kernel {QSysInfo.kernelVersion()}, "
        f"{QSysInfo.currentCpuArchitecture()})",
        f"App folder: {paths.app_base_dir()}"
        + ("" if getattr(sys, "frozen", False) else " (running from source)")))
    if log is not None:
        qInstallMessageHandler(_log_qt_message)
        # Qt still sends messages while the process shuts down, when Python
        # can no longer handle them.
        atexit.register(qInstallMessageHandler, None)
    return log


def _log_clean_end() -> None:
    qInstallMessageHandler(None)         # nothing may follow the last line
    _logger.info(session_log.CLEAN_END)


def main() -> None:
    """Launches the GUI event loop (blocks until the window closes)."""
    log = start_log(paths.log_dirs())
    try:
        app, window = start(sys.argv)
    except Exception as error:
        # Logged here because the packaged app shows its own message for an
        # error in the main script, without calling sys.excepthook.
        if log is not None:
            log.uncaught(error)
        raise
    _logger.info("The window is open")
    if log is not None:
        window.set_logs_folder(log.path.parent)
        if log.crashed is not None:
            window.show_crash(log.crashed)
            session_log.mark_reported(log.crashed)
        # When the user logs off or shuts down, the system may end the app
        # before the event loop returns.
        app.commitDataRequest.connect(lambda _manager: log.log_off())
        window.closing.connect(log.set_closing)
    code = app.exec()
    _logger.info("The event loop ended with exit code %d; the app is exiting", code)
    atexit.register(_log_clean_end)
    sys.exit(code)
