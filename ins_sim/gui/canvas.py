"""Tabbed plotly visualization panel for simulation results.

VisualizationPanel is a QTabWidget that shows one interactive plotly
page (hover, zoom, pan, modebar) per selected visualization, from the
SimulationResult a SimulationWorker emits. The worker builds the pages
off the GUI thread (ins_sim.gui.pages) into a ``run-*`` folder of a
per-session temp directory, which a localhost server serves to the
QWebEngineView of each tab. A tab creates its web view when it is first
shown and keeps it for later runs, loading each run's page only when the
tab is shown. The directory is deleted when the app quits, and
directories left behind by earlier sessions (after a crash) are deleted
when the panel is created; see ins_sim.gui.session_dir.

Note: QtWebEngineWidgets must be imported before QApplication is
created, which is why the import lives at module level — every entry
point imports this module (via main_window) before constructing the
application object.
"""

import shutil
import tempfile
import threading
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from PySide6.QtCore import QCoreApplication, Qt, QUrl
from PySide6.QtWidgets import (
    QAbstractItemView,
    QHeaderView,
    QLabel,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

try:
    from PySide6.QtWebEngineWidgets import QWebEngineView
    _WEBENGINE_ERROR = ""
except ImportError as exc:   # pragma: no cover - no Qt WebEngine, or a
    QWebEngineView = None    # system library it needs is missing
    _WEBENGINE_ERROR = str(exc)

from ins_sim.gui.pages import Page, Table, selected_pages, write_pages
from ins_sim.gui.session_dir import SessionDir, remove_abandoned


class _QuietHandler(SimpleHTTPRequestHandler):
    """File handler for the figure pages that skips stderr access logging."""

    def log_message(self, *_args) -> None:
        pass

    def handle(self) -> None:
        # A web view torn down mid-download (tab re-render) aborts its
        # socket; that's routine, not worth a stderr traceback.
        try:
            super().handle()
        except ConnectionError:
            pass


def _centered_label(text: str) -> QLabel:
    label = QLabel(text)
    label.setAlignment(Qt.AlignmentFlag.AlignCenter)
    label.setStyleSheet("color: gray; font-size: 14px;")
    return label


class _Tab(QWidget):
    """One result tab: a web view (created on first show) and an optional table.

    The page to show is set with `set_page`; it loads when `load` is called,
    which the panel does when the tab is shown.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self.view = None
        self.table: QTableWidget | None = None
        self._pending: QUrl | None = None
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        if QWebEngineView is None:
            layout.addWidget(_centered_label(
                "Plots need Qt WebEngine, which failed to load:\n"
                f"{_WEBENGINE_ERROR}\n\n"
                "If this names a missing library, install the package that "
                "provides it (see the download page). Otherwise reinstall "
                "the full PySide6 package."))

    def set_page(self, url: QUrl, table: Table | None) -> None:
        """Sets the page to load next, and replaces the table."""
        self._pending = url
        if self.table is not None:
            self.table.deleteLater()
            self.table = None
        if table is not None:
            self.table = _table_widget(table)
            self.layout().addWidget(self.table)

    def load(self) -> None:
        """Loads the pending page, creating the web view the first time."""
        if self._pending is None or QWebEngineView is None:
            return
        if self.view is None:
            self.view = QWebEngineView(self)
            self.layout().insertWidget(0, self.view, stretch=1)
        self.view.load(self._pending)
        self._pending = None


class VisualizationPanel(QTabWidget):
    """Holds one plotly web-view tab per selected visualization.

    Call render(result) with a SimulationResult to show its pages; only
    visualizations checked in result.config["visualizations"] get a tab.
    Shows a placeholder tab until the first render.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self._session: SessionDir | None = None
        self._server: ThreadingHTTPServer | None = None
        self._tabs: dict[str, _Tab] = {}
        self._run_dir: Path | None = None
        remove_abandoned()
        app = QCoreApplication.instance()
        if app is not None:
            app.aboutToQuit.connect(self.shutdown)
        self.currentChanged.connect(self._load_current)
        self.show_placeholder()

    def shutdown(self) -> None:
        """Stops the page server and deletes this session's HTML directory.

        Runs when the application quits. Safe to call more than once.
        """
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._session is not None:
            self._session.close()
            self._session = None

    def pages_dir(self) -> Path:
        """The session folder a worker writes each run's pages into."""
        return self._ensure_html_dir()

    def show_placeholder(self) -> None:
        """Clears all tabs and shows the pre-run placeholder."""
        self._clear_pages()
        self.addTab(_centered_label("Run a simulation to see results"),
                    "Results")

    def render(self, result) -> None:
        """Shows the pages of a SimulationResult, one tab each.

        Tabs shown before keep their web view and load the new page when
        they are next shown; the current tab loads it at once.

        Args:
            result: SimulationResult from SimulationWorker. When the worker
                built no pages (``result.pages`` is None), they are built
                here, on the GUI thread.
        """
        pages = getattr(result, "pages", None)
        if pages is None:                # no folder unless a page is selected
            pages = (write_pages(result, self._new_run_dir())
                     if selected_pages(result) else [])
        previous_run = self._run_dir
        self._run_dir = pages[0].path.parent if pages else None

        self.blockSignals(True)          # load only the tab left current
        while self.count():
            page = self.widget(0)
            self.removeTab(0)
            if page not in self._tabs.values():
                page.deleteLater()       # the placeholder
        for page in pages:
            tab = self._tabs.get(page.slug) or _Tab()
            self._tabs[page.slug] = tab
            tab.set_page(self._url(page), page.table)
            self.addTab(tab, page.title)
        for slug in set(self._tabs) - {page.slug for page in pages}:
            self._tabs.pop(slug).deleteLater()
        self.blockSignals(False)

        if previous_run is not None and previous_run != self._run_dir:
            shutil.rmtree(previous_run, ignore_errors=True)
        if self.count() == 0:
            self.show_placeholder()
        else:
            self._load_current()

    # ---- Tab plumbing ------------------------------------------------------

    def _load_current(self, *_args) -> None:
        tab = self.currentWidget()
        if isinstance(tab, _Tab):
            tab.load()

    def _clear_pages(self) -> None:
        """Removes and deletes all tab pages.

        QTabWidget.clear() only detaches pages; web views must be
        deleted explicitly or their Chromium render processes leak.
        """
        self.blockSignals(True)
        while self.count():
            page = self.widget(0)
            self.removeTab(0)
            page.deleteLater() # pyright: ignore[reportOptionalMemberAccess]
        self.blockSignals(False)
        self._tabs.clear()

    def _ensure_html_dir(self) -> Path:
        """Returns the per-session HTML output directory, creating it once."""
        if self._session is None:
            self._session = SessionDir()
        return self._session.path

    def _new_run_dir(self) -> Path:
        return Path(tempfile.mkdtemp(prefix="run-", dir=self._ensure_html_dir()))

    def _url(self, page: Page) -> QUrl:
        """The page's address on the local server."""
        relative = page.path.relative_to(self._ensure_html_dir()).as_posix()
        return QUrl(f"http://127.0.0.1:{self._server_port()}/{relative}")

    def _server_port(self) -> int:
        """Starts (once) a localhost HTTP server for the figure pages.

        Pages must be served over http rather than file:// because
        Chromium blocks fetch() from file origins, which MapLibre uses
        to download basemap tiles — a file-loaded map renders overlays
        but no basemap.

        Returns:
            int: The server's ephemeral port on 127.0.0.1.
        """
        if self._server is None:
            handler = partial(_QuietHandler,
                              directory=str(self._ensure_html_dir()))
            self._server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
            threading.Thread(target=self._server.serve_forever,
                             daemon=True).start()
        return self._server.server_address[1]


def _table_widget(table: Table) -> QTableWidget:
    """A read-only table exactly tall enough for its rows."""
    widget = QTableWidget(len(table.rows), len(table.columns))
    widget.setHorizontalHeaderLabels(table.columns)
    widget.setVerticalHeaderLabels(table.rows)
    for row, texts in enumerate(table.cells):
        for col, text in enumerate(texts):
            item = QTableWidgetItem(text)
            item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            widget.setItem(row, col, item)
    widget.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    widget.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
    widget.setFixedHeight(
        widget.horizontalHeader().sizeHint().height()
        + sum(widget.rowHeight(r) for r in range(widget.rowCount()))
        + 2 * widget.frameWidth())
    return widget
