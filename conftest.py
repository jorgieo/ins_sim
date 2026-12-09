"""Repository-wide pytest configuration.

`--doctest-modules` (see pyproject.toml) imports every module under
`ins_sim/` to collect doctests. The modules below need PySide6, which is an
optional extra, and `ins_sim/gui/__main__.py` launches the application when
imported, so they are excluded from collection. The GUI's Qt-free modules
(`about_info.py`, `export.py`, `figures.py`, `memory.py`, `pages.py`,
`paths.py`, `summary.py`) are still collected and tested.

With ``INS_SIM_GUI_TESTS=1`` (the CI's GUI job, which installs the gui
extra) the Qt modules are collected too, so a module that no longer imports
fails the run. `__main__.py` stays excluded either way.
"""

import os

collect_ignore = ["ins_sim/gui/__main__.py"]

if os.environ.get("INS_SIM_GUI_TESTS") != "1":
    collect_ignore += [
        "ins_sim/gui/about_dialog.py",
        "ins_sim/gui/canvas.py",
        "ins_sim/gui/main_window.py",
        "ins_sim/gui/startup.py",
        "ins_sim/gui/widgets.py",
        "ins_sim/gui/workers.py",
    ]
