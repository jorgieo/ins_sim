"""The warning about the precision mechanization without oversampling (#36).

The window runs offscreen in a subprocess. Skipped without PySide6.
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
    from PySide6.QtWidgets import QApplication
    from ins_sim.gui.main_window import MainWindow

    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    advanced = w.advanced_options
    report = {}

    def state(name):
        app.processEvents()
        text = advanced.pairing_text
        if not advanced.pairing_warning.isHidden():
            report[name + "_fits"] = text.height() >= text.heightForWidth(text.width())
        report[name] = {
            "warning": not advanced.pairing_warning.isHidden(),
            "expanded": advanced.content.isVisibleTo(w),
            "config": [w.current_config()["mechanization"],
                       w.current_config()["oversample"]],
        }

    state("fresh")
    advanced.mechanization_combo.setCurrentText("Precision")
    state("precision_collapsed")              # the section was never opened
    advanced.use_oversampling_button.click()
    state("after_button")
    advanced.oversample_spinbox.setValue(advanced.oversample_spinbox.minimum())
    state("oversampling_off_again")
    advanced.mechanization_combo.setCurrentText("Basic")
    state("basic")
    advanced.mechanization_combo.setCurrentText("Precision")
    w.reset_settings_action.trigger()
    state("reset")
    print("REPORT", json.dumps(report), flush=True)
""")


def test_warning_follows_the_settings_and_its_button_turns_oversampling_on():
    env = {**os.environ, "QT_QPA_PLATFORM": "offscreen"}
    proc = subprocess.run([sys.executable, "-c", _SCRIPT],
                          capture_output=True, text=True, timeout=120, env=env)
    assert proc.returncode == 0, proc.stderr
    line = next(l for l in proc.stdout.splitlines() if l.startswith("REPORT "))
    report = json.loads(line.removeprefix("REPORT "))

    assert report["fresh"] == {"warning": False, "expanded": False,
                               "config": ["basic", None]}
    # Shown even though the Advanced section is collapsed.
    assert report["precision_collapsed"] == {"warning": True, "expanded": False,
                                             "config": ["precision", None]}
    # The wrapped text is tall enough for all its lines, not cut off.
    assert report["precision_collapsed_fits"] is True
    assert report["oversampling_off_again_fits"] is True
    assert report["after_button"]["warning"] is False
    assert report["after_button"]["config"] == ["precision", 10]
    assert report["oversampling_off_again"]["warning"] is True
    assert report["basic"] == {"warning": False, "expanded": False,
                               "config": ["basic", None]}
    assert report["reset"]["warning"] is False
