"""Takes the documentation's screenshots of the desktop app.

Runs the GUI on the packaged mission and IMU spec with the settings of the
"Your first simulation" tutorial (10 trials, 1 s time step) and saves:

- ``main_window.png``: the window after the run, on the CEP tab;
- ``map_tab.png``: the Map tab of the same run;
- ``free_inertial.png``: the Position Errors tab after a second run with
  baro altitude aiding switched off.

The window opens on screen while the screenshots are taken, and the Map tab
needs an internet connection for its basemap tiles. Run it through
``python tools/generate_doc_plots.py --guide``.
"""

import json
import os
import sys
import tempfile
from pathlib import Path

from PySide6.QtCore import QTimer, QUrl
from PySide6.QtWidgets import QApplication

from ins_sim.gui.main_window import MainWindow

WINDOW_SIZE = (1500, 900)    # logical pixels
TRIALS = 10
TIME_STEP_S = 1.0
PLOT_TIMEOUT_MS = 30_000     # for a plotly page to draw
MAP_TIMEOUT_MS = 60_000      # basemap tiles come over the network
PAINT_MS = 500               # after the page has drawn, for the paint
POLL_MS = 250
TIMEOUT_MS = 300_000

# Returns [the page's URL, whether it has drawn] as a JSON string, because
# PySide6 hands a JavaScript array back as an empty string. A page has drawn
# when it has loaded, has at least one plotly graph, and every graph has
# laid out and drawn its SVG. With tiles=true, every map subplot's MapLibre
# map must also have loaded its style and basemap tiles.
_DRAWN_JS = """
(() => {
  const plots = [...document.querySelectorAll('.js-plotly-plot')];
  const drawn = document.readyState === 'complete' && plots.length > 0 &&
    plots.every(gd => gd._fullLayout && gd.querySelector('.main-svg'));
  const tiles = %s;
  const mapsReady = !tiles || (drawn && plots.every(gd => {
    const ids = (gd._fullLayout._subplots && gd._fullLayout._subplots.map) || [];
    return ids.length > 0 && ids.every(id => {
      const map = gd._fullLayout[id] && gd._fullLayout[id]._subplot &&
                  gd._fullLayout[id]._subplot.map;
      return map && map.loaded() && map.areTilesLoaded();
    });
  }));
  return JSON.stringify([location.href, drawn && mapsReady]);
})()
"""


def take_screenshots(out_dir: Path) -> None:
    """Runs the tutorial's simulations in the GUI and saves the screenshots.

    Run from source, the app keeps its mission and IMU-spec folders in the
    current folder. The screenshots are taken from an empty temporary
    folder, so the app starts from fresh copies of the packaged files
    rather than from any local edits.

    Args:
        out_dir: Folder to write the PNG files into.
    """
    out_dir = Path(out_dir).resolve()
    previous_cwd = Path.cwd()
    with tempfile.TemporaryDirectory(prefix="ins_sim_screenshots_",
                                     ignore_cleanup_errors=True) as home:
        os.chdir(home)
        try:
            _run_tutorial(out_dir)
        finally:
            os.chdir(previous_cwd)


def _run_tutorial(out_dir: Path) -> None:
    """Drives the main window through the tutorial's two runs."""
    app = QApplication.instance() or QApplication(sys.argv)
    window = MainWindow()
    window.resize(*WINDOW_SIZE)
    window.show()
    window.iterations_spinbox.setValue(TRIALS)
    window.dt_spinbox.setValue(TIME_STEP_S)
    tabs = window.visualization_panel

    def save(name: str) -> None:
        if not window.grab().save(str(out_dir / name)):
            raise OSError(f"could not write {out_dir / name}")
        print(f"  {name}", flush=True)

    def select_tab(title: str) -> None:
        titles = [tabs.tabText(i) for i in range(tabs.count())]
        tabs.setCurrentIndex(titles.index(title))

    def drawn(title: str, timeout_ms: int, tiles: bool = False):
        """Shows a tab and waits until its page has drawn.

        Polls the page until it belongs to the current run and every
        plotly graph on it has drawn, then waits `PAINT_MS` for the paint.
        A tab that showed the previous run keeps that page until the new
        one starts loading, and the web view's URL changes only then too,
        so the check compares the page's URL with the current run's folder
        (set by `render` before any page loads).

        Raises:
            TimeoutError: The page did not draw within `timeout_ms`.
        """
        select_tab(title)
        tab = tabs.currentWidget()
        state = {"drawn": False}

        def report(result) -> None:
            if result:
                href, done = json.loads(result)
                run_dir = tabs._run_dir
                state["drawn"] = (bool(done) and run_dir is not None and
                                  QUrl(href).path().startswith(f"/{run_dir.name}/"))

        waited = 0
        while not state["drawn"]:
            if waited >= timeout_ms:
                raise TimeoutError(f"The {title} tab did not draw within "
                                   f"{timeout_ms // 1000} s")
            if tab.view is not None:
                tab.view.page().runJavaScript(
                    _DRAWN_JS % ("true" if tiles else "false"), 0, report)
            yield POLL_MS
            waited += POLL_MS
        yield PAINT_MS

    def run():
        """Clicks Run and waits until the results are shown."""
        previous = window.last_result
        window.run_button.click()
        while window.last_result is previous or window.is_running():
            yield POLL_MS

    def steps():
        yield from run()
        yield from drawn("CEP", PLOT_TIMEOUT_MS)
        save("main_window.png")
        yield from drawn("Map", MAP_TIMEOUT_MS, tiles=True)
        save("map_tab.png")
        window.baro_aiding_checkbox.setChecked(False)
        yield from run()
        yield from drawn("Position Errors", PLOT_TIMEOUT_MS)
        save("free_inertial.png")

    sequence = steps()
    outcome = {"finished": False, "error": None}

    def advance() -> None:
        try:
            delay = next(sequence)
        except StopIteration:
            outcome["finished"] = True
            app.quit()
        except Exception as error:  # a step failed: stop, and raise it below
            outcome["error"] = error
            app.quit()
        else:
            QTimer.singleShot(delay, advance)

    QTimer.singleShot(0, advance)
    QTimer.singleShot(TIMEOUT_MS, app.quit)
    app.exec()

    # A simulation still running at the deadline cannot be cancelled: let it
    # finish, so that its thread is not destroyed while it runs. The thread
    # normally stops on a request queued to the event loop that has just
    # quit, so ask it to stop directly first.
    thread = window._thread
    if thread is not None:
        thread.quit()
        thread.wait()

    # Stopping early must not look like success, or the screenshots would
    # silently stay as they were.
    if outcome["error"] is not None:
        raise RuntimeError("Taking the screenshots failed") from outcome["error"]
    if not outcome["finished"]:
        raise TimeoutError(
            f"The screenshots were not finished within {TIMEOUT_MS // 1000} s")
