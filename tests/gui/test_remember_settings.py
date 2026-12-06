"""The settings and the window geometry are remembered between sessions (#21).

Each session runs the app offscreen in its own subprocess, from a temp
folder holding the user folders, with its own INI file. Skipped without
PySide6.
"""

import json
import os
import shutil
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from ins_sim.config import default_imu_spec_path, default_trajectory_path

pytest.importorskip("PySide6.QtWebEngineWidgets")

# MODE "write" changes every setting, then closes the window; "read" only
# reports what a new window shows.
_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtCore import QSettings
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow

    mode, ini, mission = sys.argv[1:4]
    app = QApplication(sys.argv)
    settings = QSettings(ini, QSettings.Format.IniFormat)
    w = MainWindow(settings=settings)
    w.show()
    if mode == "write":
        assert w.file_selector.select_path(mission)
        combo = w.imu_spec_selector._combo
        combo.setCurrentIndex(combo.findText("other_imu.yaml"))
        w.iterations_spinbox.setValue(7)
        w.dt_spinbox.setValue(0.5)
        w.baro_aiding_checkbox.setChecked(False)
        w.advanced_options.set_mechanization("precision")
        w.advanced_options.set_oversample(10)
        w.visualization_options.set_selected({"cep": False, "map": False})
        w.resize(1000, 750)
        app.processEvents()
    report = {"config": w.current_config(), "log": w.log_view.toPlainText(),
              "size": [w.width(), w.height()]}
    w.close()
    print("REPORT", json.dumps(report), flush=True)
""")


@pytest.fixture
def app_dir(tmp_path):
    """A temp folder with the user folders, an extra IMU spec, and a mission elsewhere."""
    (tmp_path / "imu_specs").mkdir()
    shutil.copy(default_imu_spec_path(), tmp_path / "imu_specs" / "other_imu.yaml")
    (tmp_path / "elsewhere").mkdir()
    shutil.copy(default_trajectory_path(), tmp_path / "elsewhere" / "my_mission.yaml")
    # The default offscreen screen is 800 x 600, smaller than the window.
    (tmp_path / "screen.json").write_text(json.dumps({"screens": [{
        "name": "big", "x": 0, "y": 0, "width": 1920, "height": 1080,
        "logicalDpi": 96, "logicalBaseDpi": 96, "dpr": 1}]}), encoding="utf-8")
    return tmp_path


def _session(app_dir, mode):
    repo = Path(__file__).resolve().parents[2]
    # A relative path: the colon of "C:" would split the platform options.
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen:configfile=screen.json",
           "PYTHONPATH": os.pathsep.join([str(repo), os.environ.get("PYTHONPATH", "")])}
    mission = app_dir / "elsewhere" / "my_mission.yaml"
    proc = subprocess.run(
        [sys.executable, "-c", _SCRIPT, mode, str(app_dir / "settings.ini"), str(mission)],
        cwd=app_dir, capture_output=True, text=True, timeout=120, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    return json.loads(line.removeprefix("REPORT "))


def test_every_setting_survives_a_restart(app_dir):
    written = _session(app_dir, "write")
    config = written["config"]
    assert Path(config["trajectory_path"]).name == "my_mission.yaml"
    assert Path(config["imu_spec_path"]).name == "other_imu.yaml"
    assert config["visualizations"]["cep"] is False

    restored = _session(app_dir, "read")
    assert restored["config"] == config
    assert restored["size"] == written["size"] == [1000, 750]
    assert restored["log"] == ""


def test_a_missing_file_falls_back_to_the_default(app_dir):
    _session(app_dir, "write")
    (app_dir / "elsewhere" / "my_mission.yaml").unlink()
    restored = _session(app_dir, "read")
    assert Path(restored["config"]["trajectory_path"]).name == "bqn_departure.yaml"
    assert ("The last mission, my_mission.yaml, no longer exists; "
            "using bqn_departure.yaml.") in restored["log"]
    # The other settings are still restored.
    assert Path(restored["config"]["imu_spec_path"]).name == "other_imu.yaml"
    assert restored["config"]["n_iterations"] == 7


def test_unreadable_values_keep_their_defaults(app_dir):
    (app_dir / "settings.ini").write_text(textwrap.dedent("""
        [General]
        n_iterations=lots
        dt_s=nan
        baro_aiding=maybe
        mechanization=quantum
        oversample=x
        window/geometry=not bytes

        [visualizations]
        cep=perhaps
        map=false
        """), encoding="utf-8")
    restored = _session(app_dir, "read")["config"]
    assert (restored["n_iterations"], restored["dt_s"], restored["baro_aiding"],
            restored["mechanization"], restored["oversample"]) == (
        50, 0.1, True, "basic", None)
    assert restored["visualizations"]["cep"] is True
    assert restored["visualizations"]["map"] is False


def test_a_window_without_settings_saves_nothing(app_dir):
    script = textwrap.dedent("""
        import sys
        from PySide6.QtWidgets import QApplication
        from ins_sim.gui.main_window import MainWindow
        app = QApplication(sys.argv)
        w = MainWindow()
        w.show()
        w.save_settings()
        w.close()
        print("REPORT", w._settings is None)
    """)
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", script], cwd=app_dir,
                          capture_output=True, text=True, timeout=120, env=env)
    assert proc.returncode == 0, proc.stderr
    assert "REPORT True" in proc.stdout
    assert not (app_dir / "settings.ini").exists()
