"""A splash screen shows while the app loads (#26).

Starts the app offscreen in a subprocess, with the user settings in a temp
folder, and records what is loaded when the splash appears and which stages
it shows. Skipped without PySide6.
"""

import json
import os
import subprocess
import sys
import textwrap

import pytest

pytest.importorskip("PySide6.QtWebEngineWidgets")

_SCRIPT = textwrap.dedent("""
    import json, sys
    from PySide6.QtCore import QSettings

    QSettings.setPath(QSettings.Format.IniFormat, QSettings.Scope.UserScope, sys.argv[1])
    heavy = ["PySide6.QtWebEngineWidgets", "numpy", "scipy", "plotly",
             "ins_sim.gui.main_window"]
    report = {"messages": []}
    from ins_sim.gui import startup
    show, message = startup.Splash.show, startup.Splash.show_message

    def recording_show(self):
        report["loaded_at_show"] = [m for m in heavy if m in sys.modules]
        show(self)

    def recording_message(self, text):
        report["messages"].append(text)
        message(self, text)

    startup.Splash.show = recording_show
    startup.Splash.show_message = recording_message

    app, window = startup.start(sys.argv[:1])
    report["window_visible"] = window.isVisible()
    report["splashes_visible"] = [str(w) for w in app.topLevelWidgets()
                                  if isinstance(w, startup.Splash) and w.isVisible()]
    print("REPORT", json.dumps(report), flush=True)
""")


def test_the_splash_shows_before_the_heavy_imports(tmp_path):
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT, str(tmp_path)],
                          capture_output=True, text=True, timeout=120, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    assert report["loaded_at_show"] == []
    assert report["messages"][0] == "Loading Qt WebEngine..."
    assert report["messages"][-1] == "Building the window..."
    assert report["window_visible"] is True
    assert report["splashes_visible"] == []
