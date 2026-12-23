"""The result pages are built off the GUI thread, and the tabs reuse their views (#16).

The app runs offscreen in a subprocess: two short runs, with the figure
builders wrapped to record the thread they run on. Skipped without PySide6.
"""

import json
import os
import subprocess
import sys
import textwrap

import pytest

pytest.importorskip("PySide6.QtWebEngineWidgets")

_SCRIPT = textwrap.dedent("""
    import json, os, sys, threading
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui import figures
    from ins_sim.gui.main_window import MainWindow

    threads = set()
    for name in [n for n in dir(figures) if n.startswith("figure_")]:
        def wrapped(*args, _f=getattr(figures, name), **kwargs):
            threads.add(threading.current_thread() is threading.main_thread())
            return _f(*args, **kwargs)
        setattr(figures, name, wrapped)

    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    w.iterations_spinbox.setValue(2)
    w.dt_spinbox.setValue(1.0)
    panel = w.visualization_panel
    report = {}

    def tabs():
        return [panel.widget(i) for i in range(panel.count())]

    def snapshot():
        return {
            "titles": [panel.tabText(i) for i in range(panel.count())],
            "has_view": [t.view is not None for t in tabs()],
            "views": [id(t.view) if t.view is not None else None for t in tabs()],
            "run_dir": str(panel._run_dir),
            "run_dir_exists": panel._run_dir.is_dir(),
            "progress": w.progress_bar.value(),
        }

    def when_done(then):
        def poll():
            if w.is_running() or w.last_result is None:
                return QTimer.singleShot(100, poll)
            then()
        QTimer.singleShot(100, poll)

    def first_done():
        report["first"] = snapshot()
        panel.setCurrentIndex(panel.count() - 1)          # the Map tab
        report["after_select"] = snapshot()
        w.last_result = None
        w.run_button.click()
        when_done(second_done)

    def second_done():
        report["second"] = snapshot()
        report["first_dir_exists"] = os.path.isdir(report["first"]["run_dir"])
        report["builder_on_gui_thread"] = sorted(threads)
        app.quit()

    QTimer.singleShot(0, w.run_button.click)
    when_done(first_done)
    QTimer.singleShot(150_000, lambda: app.exit(3))   # watchdog: never hang CI
    code = app.exec()
    print("REPORT", json.dumps(report), flush=True)
    sys.exit(code)
""")


def test_pages_build_off_the_gui_thread_and_tabs_reuse_their_views():
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT],
                          capture_output=True, text=True, timeout=240, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    # Every figure was built in the worker thread, never on the GUI thread.
    assert report["builder_on_gui_thread"] == [False]

    first = report["first"]
    assert first["titles"] == ["CEP", "Error Budget", "Attitude Errors",
                               "Velocity Errors", "Position Errors",
                               "3D Trajectory", "Map"]
    assert first["progress"] == 100 and first["run_dir_exists"]
    # Only the tab on show has loaded its page.
    assert first["has_view"] == [True] + [False] * 6
    assert report["after_select"]["has_view"] == [True] + [False] * 5 + [True]

    second = report["second"]
    # The second run reuses the views, in a new folder; the old one is gone.
    assert second["views"][0] == first["views"][0]
    assert second["views"][-1] == report["after_select"]["views"][-1]
    assert second["run_dir"] != first["run_dir"] and second["run_dir_exists"]
    assert report["first_dir_exists"] is False


_LANDING_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.widgets import VISUALIZATION_CHOICES
    from ins_sim.gui.canvas import VisualizationPanel
    from ins_sim.gui.workers import SimulationWorker

    app = QApplication(sys.argv)
    panel = VisualizationPanel()
    results, errors = [], []
    worker = SimulationWorker(
        {"trajectory_path": sys.argv[1], "n_iterations": 3, "dt_s": 1.0,
         "visualizations": {slug: slug == "landings" for slug in VISUALIZATION_CHOICES}},
        pages_dir=panel.pages_dir())
    worker.simulation_finished.connect(results.append)
    worker.error_occurred.connect(errors.append)
    worker.run()
    assert not errors, errors

    panel.resize(900, 600)
    panel.show()
    panel.render(results[0])
    count = "document.querySelectorAll('.scatterlayer .trace').length"

    def poll():
        view = panel.widget(0).view
        if view is None:
            return QTimer.singleShot(200, poll)
        view.page().runJavaScript(count, 0, drawn)

    def drawn(n):
        if not n:
            return QTimer.singleShot(200, poll)
        print("REPORT", json.dumps([panel.tabText(0), panel.count(), n]), flush=True)
        app.quit()

    QTimer.singleShot(200, poll)
    QTimer.singleShot(90_000, lambda: app.exit(3))   # watchdog: never hang CI
    sys.exit(app.exec())
""")


def test_the_landings_page_renders_for_a_mission_with_a_landing(tmp_path):
    mission = tmp_path / "landing.yaml"
    mission.write_text("""format: 2
simulation_time: {dt_s: 1.0}
start:
  airborne: {lat_deg: 18.5, lon_deg: -67.4, alt_ft: 2000, heading_deg: 80, speed_kt: 160}
phases:
  - type: landing
    site: {lat_deg: 18.5, lon_deg: -67.1, elevation_ft: 200, heading_deg: 80}
    approach: {speed_kt: 140}
    touchdown: {speed_kt: 120}
""", encoding="utf-8")
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _LANDING_SCRIPT, str(mission)],
                          capture_output=True, text=True, timeout=180, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    title, tabs, traces = json.loads(line.removeprefix("REPORT "))
    assert (title, tabs) == ("Landings", 1)
    assert traces >= 3                          # trials, the limits and the ellipse


def test_worker_creates_no_run_folder_when_no_page_is_selected(tmp_path):
    from ins_sim.config import default_imu_spec_path, default_trajectory_path
    from ins_sim.gui.pages import PAGES
    from ins_sim.gui.workers import SimulationWorker

    def run(**visualizations):
        config = {"trajectory_path": str(default_trajectory_path()),
                  "imu_spec_path": str(default_imu_spec_path()),
                  "n_iterations": 2, "dt_s": 5.0, "baro_aiding": True,
                  "visualizations": {slug: False for slug, _ in PAGES} | visualizations}
        worker = SimulationWorker(config, pages_dir=tmp_path)
        results, errors = [], []
        worker.simulation_finished.connect(results.append)
        worker.error_occurred.connect(errors.append)
        worker.run()
        assert errors == []
        return results[0]

    assert run().pages == []
    assert list(tmp_path.iterdir()) == []

    pages = run(cep=True).pages
    assert [p.slug for p in pages] == ["cep"]
    assert [d.name.startswith("run-") for d in tmp_path.iterdir() if d.is_dir()] == [True]
