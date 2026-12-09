"""The app's icon loads from the installed package (#28).

Runs offscreen in a subprocess. Skipped without PySide6.
"""

import json
import os
import subprocess
import sys
import textwrap
from importlib.resources import files

import pytest

pytest.importorskip("PySide6.QtWebEngineWidgets")

_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow
    from ins_sim.gui.startup import app_icon

    app = QApplication(sys.argv)
    icon = app_icon()
    w = MainWindow()
    print("REPORT", json.dumps({"null": icon.isNull(),
                                "sizes": [s.width() for s in icon.availableSizes()],
                                "window_null": w.windowIcon().isNull()}), flush=True)
""")


def test_the_icon_files_ship_with_the_package():
    assets = files("ins_sim.gui").joinpath("assets")
    for name in ("app.svg", "app.png", "app.ico"):
        assert assets.joinpath(name).is_file(), name


def test_the_window_has_the_icon():
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT],
                          capture_output=True, text=True, timeout=120, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))
    assert report["null"] is False and report["window_null"] is False
    assert max(report["sizes"]) >= 256
