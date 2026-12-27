"""Main application window for the INS simulator GUI.

Left-hand control panel holds the configuration widgets and run
controls; the right-hand VisualizationPanel shows one interactive plotly
tab per selected visualization after a run. Simulations run in a
background QThread via SimulationWorker so the UI stays responsive.
"""

import logging
import math
import threading
from pathlib import Path

from PySide6.QtCore import (QByteArray, QElapsedTimer, QObject, QSettings, QThread,
                            QTimer, QUrl, Qt, Signal)
from PySide6.QtGui import QDesktopServices, QFontDatabase, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QCheckBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from ins_sim.config.checks import ConfigError, read_imu_spec, read_mission
from ins_sim.gui.canvas import VisualizationPanel
from ins_sim.gui import memory
from ins_sim.gui.about_dialog import AboutDialog
from ins_sim.gui.export import export_run
from ins_sim.gui.paths import imu_specs_dir, trajectories_dir
from ins_sim.gui.startup import app_icon
from ins_sim.gui.summary import summary_cards
from ins_sim.gui.widgets import (
    AdvancedOptions,
    DEFAULT_IMU_SPEC_NAME,
    DEFAULT_TRAJECTORY_NAME,
    DtSpinBox,
    IterationsSpinBox,
    MessageBar,
    SummaryCards,
    VisualizationOptions,
    YamlFileSelector,
    is_imu_spec_yaml,
    is_trajectory_yaml,
)
from ins_sim.gui.workers import PartialRun, SimulationResult, SimulationWorker

CONTROL_PANEL_WIDTH = 320
RUN_TEXT = "Run Simulation"
CANCEL_TEXT = "Cancel"
CANCELLING_TEXT = "Cancelling..."
_logger = logging.getLogger(__name__)

#: Fewest completed trials worth plotting: the 3-sigma bands need 2.
MIN_TRIALS_TO_SHOW = 2


class _ExportJob(QObject):
    """Runs `export_run` in a background thread and reports back.

    Signals:
        finished (str): The folder written.
        failed (str): What went wrong.
    """

    finished = Signal(str)
    failed = Signal(str)

    def start(self, result, folder: str) -> None:
        threading.Thread(target=self._run, args=(result, folder), daemon=True).start()

    def _run(self, result, folder: str) -> None:
        try:
            out = export_run(result, folder)
        except Exception as error:
            _logger.exception("The export failed")
            self.failed.emit(f"{type(error).__name__}: {error}")
        else:
            self.finished.emit(str(out))


class MainWindow(QMainWindow):
    """Top-level window: control panel on the left, visualization tabs on the right.

    Signals:
        configChanged: Emitted whenever any configuration widget changes,
            so listeners can re-read current_config().
        closing: Emitted with True when the window is asked to close, and
            with False if the user then keeps it open.
    """

    configChanged = Signal()
    closing = Signal(bool)

    def __init__(self, parent=None, settings: QSettings | None = None):
        """Builds the window.

        Args:
            parent: The parent widget.
            settings: Where to remember the settings between sessions (see
                `user_settings`). They are restored here and saved when the
                window closes. With None, the default, nothing is read or
                written, so tests never touch the user's settings.
        """
        super().__init__(parent)
        self.setWindowTitle("INS Monte Carlo Simulator")
        self.setWindowIcon(app_icon())
        self.resize(1200, 700)
        self._settings = settings

        self.last_result: SimulationResult | None = None
        self._thread: QThread | None = None
        self._worker: SimulationWorker | None = None
        self._pending_partial: PartialRun | None = None
        self._closing = False   # the user chose to quit; close once the run stops
        self._export_job: _ExportJob | None = None
        self._logs_folder: Path | None = None

        # ---- Left control panel -------------------------------------------
        self.file_selector = YamlFileSelector(
            DEFAULT_TRAJECTORY_NAME, "Select trajectory file",
            file_filter=is_trajectory_yaml, user_dir=trajectories_dir())
        self.imu_spec_selector = YamlFileSelector(
            DEFAULT_IMU_SPEC_NAME, "Select IMU spec file",
            file_filter=is_imu_spec_yaml, user_dir=imu_specs_dir())
        self.iterations_spinbox = IterationsSpinBox()
        self.dt_spinbox = DtSpinBox()
        self.baro_aiding_checkbox = QCheckBox("Baro altitude aiding")
        self.baro_aiding_checkbox.setChecked(True)
        self.baro_aiding_checkbox.setToolTip(
            "Checked: baro-damped vertical channel (third-order loop on the "
            "barometric altitude,\nwith the errors in the IMU spec's baro "
            "block; ideal without one).\nUnchecked: free-inertial vertical "
            "channel — inherently unstable, altitude error diverges.")
        self.advanced_options = AdvancedOptions()
        self.visualization_options = VisualizationOptions()

        trajectory_group = QGroupBox("Trajectory")
        trajectory_layout = QVBoxLayout(trajectory_group)
        trajectory_layout.addWidget(self.file_selector)

        simulation_group = QGroupBox("Simulation")
        simulation_layout = QFormLayout(simulation_group)
        simulation_layout.addRow("IMU spec:", self.imu_spec_selector)
        simulation_layout.addRow("Monte Carlo iterations:", self.iterations_spinbox)
        simulation_layout.addRow("Time step (dt):", self.dt_spinbox)
        simulation_layout.addRow("", self.baro_aiding_checkbox)
        simulation_layout.addRow(self.advanced_options)

        self.run_button = QPushButton(RUN_TEXT)
        self.clear_button = QPushButton("Clear results")
        self.clear_button.setToolTip(
            "Remove the plots, clear the log and reset the progress bar")
        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)
        self.progress_bar.setTextVisible(True)
        self.progress_bar.setFixedWidth(220)
        self.stage_label = QLabel()
        self.elapsed_label = QLabel()
        self.elapsed_label.setToolTip("Time since the run started")
        self.elapsed_label.hide()
        self._clock = QElapsedTimer()
        self._clock_timer = QTimer(self)
        self._clock_timer.setInterval(500)
        self._clock_timer.timeout.connect(self._show_elapsed)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumHeight(140)
        self.log_view.setFont(
            QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont))

        control_panel = QWidget()
        control_panel.setFixedWidth(CONTROL_PANEL_WIDTH)
        control_layout = QVBoxLayout(control_panel)
        control_layout.addWidget(trajectory_group)
        control_layout.addWidget(simulation_group)
        control_layout.addWidget(self.visualization_options)
        run_row = QHBoxLayout()
        run_row.addWidget(self.run_button, stretch=2)
        run_row.addWidget(self.clear_button, stretch=1)
        control_layout.addLayout(run_row)
        control_layout.addWidget(self.log_view)
        control_layout.addStretch()

        # ---- Right plot area ----------------------------------------------
        self.message_bar = MessageBar()
        self.visualization_panel = VisualizationPanel()
        results_area = QVBoxLayout()
        self.summary_cards = SummaryCards()
        results_area.addWidget(self.message_bar)
        results_area.addWidget(self.summary_cards)
        results_area.addWidget(self.visualization_panel, stretch=1)

        central = QWidget()
        central_layout = QHBoxLayout(central)
        central_layout.addWidget(control_panel)
        central_layout.addLayout(results_area, stretch=1)
        self.setCentralWidget(central)

        # ---- Status bar: the run's stage, elapsed time and progress --------
        self.statusBar().addWidget(self.stage_label, stretch=1)
        self.statusBar().addPermanentWidget(self.elapsed_label)
        self.statusBar().addPermanentWidget(self.progress_bar)

        # ---- Menu bar -----------------------------------------------------
        file_menu = self.menuBar().addMenu("&File")
        self.export_action = file_menu.addAction("&Export results...")
        self.export_action.setShortcut(QKeySequence("Ctrl+E"))
        self.export_action.setEnabled(False)
        self.export_action.triggered.connect(self.export_results)
        settings_menu = self.menuBar().addMenu("&Settings")
        self.reset_settings_action = settings_menu.addAction(
            "&Reset settings to defaults")
        self.reset_settings_action.triggered.connect(self.reset_settings)
        help_menu = self.menuBar().addMenu("&Help")
        self.open_logs_action = help_menu.addAction("Open &logs folder")
        self.open_logs_action.setEnabled(False)          # until set_logs_folder
        self.open_logs_action.triggered.connect(
            lambda: self._open(self._logs_folder, "logs folder"))
        help_menu.addSeparator()
        self.about_action = help_menu.addAction("&About…")
        self.about_action.triggered.connect(self._show_about)

        self.file_selector.fileSelected.connect(self._on_config_changed)
        self.imu_spec_selector.fileSelected.connect(self._on_config_changed)
        self.iterations_spinbox.valueChanged.connect(self._on_config_changed)
        self.dt_spinbox.valueChanged.connect(self._on_config_changed)
        self.baro_aiding_checkbox.toggled.connect(self._on_config_changed)
        self.advanced_options.optionsChanged.connect(self._on_config_changed)
        self.visualization_options.optionsChanged.connect(self._on_config_changed)
        self.run_button.clicked.connect(self._on_run_button_clicked)
        self.clear_button.clicked.connect(self.clear_results)
        QShortcut(QKeySequence(Qt.Key.Key_Escape), self,
                  activated=self.cancel_run)
        self.restore_settings()

    def current_config(self) -> dict:
        """Returns the full configuration state in one dict.

        Returns:
            dict: ``trajectory_path`` (str | None), ``imu_spec_path``
                (str | None), ``n_iterations`` (int), ``dt_s`` (float),
                ``baro_aiding`` (bool), ``mechanization`` ("basic" or
                "precision"), ``oversample`` (int | None), and
                ``visualizations`` ({key: bool}).
        """
        return {
            "trajectory_path": self.file_selector.current_path(),
            "imu_spec_path": self.imu_spec_selector.current_path(),
            "n_iterations": self.iterations_spinbox.value(),
            "dt_s": self.dt_spinbox.value(),
            "baro_aiding": self.baro_aiding_checkbox.isChecked(),
            "mechanization": self.advanced_options.mechanization(),
            "oversample": self.advanced_options.oversample(),
            "visualizations": self.visualization_options.selected_options(),
        }

    def _show_about(self) -> None:
        AboutDialog(self).exec()

    # ---- Simulation run lifecycle -----------------------------------------

    def is_running(self) -> bool:
        """True while a simulation runs, including while it is cancelling."""
        return self._thread is not None

    def cancel_run(self) -> None:
        """Asks the running simulation to stop after the current trial.

        The previous results stay on screen. Does nothing when no run is
        active or a cancellation is already pending.
        """
        if self._worker is None or self._worker.cancel_requested:
            return
        self._worker.request_cancel()
        self.run_button.setEnabled(False)
        self.run_button.setText(CANCELLING_TEXT)
        self._log("Cancelling after the current trial...")

    def _on_run_button_clicked(self) -> None:
        if self.is_running():
            self.cancel_run()
        else:
            self._on_run_clicked()

    def _on_run_clicked(self) -> None:
        self.message_bar.clear()
        problem = self.check_files()
        if problem is not None:
            self.show_error(problem)
            return
        if not self.check_memory():
            return
        self._set_progress(0)
        self.stage_label.setText("Starting...")
        self._clock.start()
        self._show_elapsed()
        self.elapsed_label.show()
        self._clock_timer.start()
        self._start_worker(SimulationWorker(
            self.current_config(), pages_dir=self.visualization_panel.pages_dir()))

    def _show_elapsed(self) -> None:
        minutes, seconds = divmod(self._clock.elapsed() // 1000, 60)
        self.elapsed_label.setText(f"{minutes}:{seconds:02d}")

    def check_files(self) -> str | None:
        """Checks the selected mission and IMU spec before a run.

        Returns:
            str | None: The first problem found, naming the file and line,
                or None when both files can be used.
        """
        config = self.current_config()
        if not config["trajectory_path"]:
            return "No mission is selected."
        try:
            read_mission(config["trajectory_path"])
            if config["imu_spec_path"]:
                read_imu_spec(config["imu_spec_path"])
        except ConfigError as error:
            return str(error)
        return None

    def check_memory(self) -> bool:
        """Asks before a run whose results need over half of the memory.

        The estimate is trials x samples x 15 values x 8 bytes, from the
        mission's duration at the chosen time step. Nothing is asked when
        the computer's memory can't be read or the estimate fails.

        Returns:
            bool: True to start the run.
        """
        config = self.current_config()
        try:
            n_samples = memory.mission_samples(config["trajectory_path"], config["dt_s"])
        except Exception:            # the run itself will report the problem
            return True
        needed = memory.result_bytes(config["n_iterations"], n_samples)
        total = memory.physical_memory()
        if not memory.needs_confirmation(needed, total):
            return True
        return self._confirm_memory(needed, total)

    def _confirm_memory(self, needed: int, total: int) -> bool:
        answer = QMessageBox.question(
            self, "Not enough memory",
            f"This run needs about {memory.format_gb(needed)} of memory for its "
            f"results, more than half of this computer's {memory.format_gb(total)}. "
            "Run it anyway?\n\nFewer trials or a larger time step need less.",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        return answer == QMessageBox.Yes

    def show_error(self, message: str) -> None:
        """Shows a problem in the message bar above the results, and logs it."""
        self.message_bar.show_message(message)
        self._log(f"Error: {message}", logging.ERROR)

    def set_logs_folder(self, folder: Path) -> None:
        """Says where the session logs are, which enables **Open logs folder**."""
        self._logs_folder = folder
        self.open_logs_action.setEnabled(True)

    def show_crash(self, log_path: Path) -> None:
        """Says that the last session ended unexpectedly, and offers its log."""
        _logger.info("The last session ended unexpectedly; its log is %s", log_path)
        self.message_bar.show_message(
            "The last session ended unexpectedly. Its log may show why.",
            "Open log", lambda: self._open(log_path, "log"))

    def _open(self, path: Path, what: str) -> None:
        """Opens a file or folder in the system's program for it."""
        if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(path))):
            self.message_bar.show_message(f"Could not open the {what}. It is {path}")

    def _log(self, text: str, level: int = logging.INFO) -> None:
        """Adds a line to the log panel, and to the session's log.

        The worker's lines only pass through the panel: it writes its own to
        the session's log.
        """
        self.log_view.appendPlainText(text)
        _logger.log(level, "%s", text)

    def _start_worker(self, worker: SimulationWorker) -> None:
        self._set_controls_enabled(False)
        self.run_button.setText(CANCEL_TEXT)
        self.run_button.setToolTip("Stop after the current trial (Esc)")
        self.run_button.setEnabled(True)

        self._thread = QThread(self)
        self._worker = worker
        self._worker.moveToThread(self._thread)

        self._thread.started.connect(self._worker.run)
        self._worker.progress_updated.connect(self.progress_bar.setValue)
        self._worker.log_message.connect(self.log_view.appendPlainText)
        self._worker.stage_changed.connect(self.stage_label.setText)
        self._worker.simulation_finished.connect(self._on_finished)
        self._worker.error_occurred.connect(self._on_error)
        self._worker.simulation_cancelled.connect(self._on_cancelled)

        self._worker.simulation_finished.connect(self._thread.quit)
        self._worker.error_occurred.connect(self._thread.quit)
        self._worker.simulation_cancelled.connect(self._thread.quit)
        self._thread.finished.connect(self._on_thread_finished)

        _logger.info("Starting the worker thread")
        self._thread.start()

    def _on_finished(self, result: SimulationResult) -> None:
        if self._closing:
            return
        self.last_result = result
        self.stage_label.setText(f"Finished in {result.elapsed_s:.1f} s")
        self.summary_cards.show_cards(result.summary or summary_cards(result))
        self.visualization_panel.render(result)

    # ---- Export -------------------------------------------------------------

    def export_results(self, folder: str | None = None) -> None:
        """Saves the results on screen into a new subfolder of a chosen folder.

        Asks for the folder unless one is given. The files are written in a
        background thread (see ins_sim.gui.export); the log reports the
        subfolder, and a failure shows in the message bar.
        """
        if self.last_result is None or self.is_running() or self._export_job is not None:
            return
        if not folder:
            folder = QFileDialog.getExistingDirectory(self, "Export results to")
            if not folder:
                return
        self._export_job = _ExportJob()
        self._export_job.finished.connect(self._on_exported)
        self._export_job.failed.connect(self._on_export_failed)
        # The next run would delete the pages being copied: wait for the export.
        self._set_controls_enabled(False)
        self.run_button.setEnabled(False)
        self._log("Exporting the results...")
        self._export_job.start(self.last_result, folder)

    def _on_exported(self, out: str) -> None:
        self._log(f"Exported to {out}")
        self._export_done()

    def _on_export_failed(self, message: str) -> None:
        self.show_error(f"The export failed: {message}")
        self._export_done()

    def _export_done(self) -> None:
        self._export_job = None
        if self._closing:                # the user closed the window meanwhile
            self.close()
            return
        self._set_controls_enabled(True)
        self.run_button.setEnabled(True)

    def is_exporting(self) -> bool:
        """True while an export is being written."""
        return self._export_job is not None

    def _update_export_action(self) -> None:
        self.export_action.setEnabled(
            self.last_result is not None and not self.is_running()
            and self._export_job is None)

    def _on_error(self, message: str) -> None:
        if self._closing:
            return
        self.stage_label.setText("Failed")
        self.show_error(f"The run failed: {message}")

    def _on_cancelled(self, partial: PartialRun | None) -> None:
        self._set_progress(0, "Cancelled")
        self.stage_label.setText("Cancelled")
        if not self._closing:
            self._pending_partial = partial     # offered once the thread ends

    def _on_thread_finished(self) -> None:
        # The thread emits finished just before it ends. Wait for the end, and
        # only then let the worker go: Python deletes it with its last
        # reference. Connecting finished to the worker's deleteLater as well
        # would delete it in the worker thread at the same moment, and
        # deleting it twice crashes the app (#297).
        self._thread.wait()
        _logger.info("The worker thread ended")
        self._thread.deleteLater()
        self._thread = None
        self._worker = None
        if self._closing:
            self.close()
            return
        partial, self._pending_partial = self._pending_partial, None
        if partial is not None:
            if partial.n_done < MIN_TRIALS_TO_SHOW:
                self._log(
                    f"Only {partial.n_done} trial completed; at least "
                    f"{MIN_TRIALS_TO_SHOW} are needed to show results.")
            elif self._confirm_partial(partial.n_done, partial.n_requested):
                self._set_progress(100, f"{partial.n_done}/"
                                        f"{partial.n_requested} trials")
                self._start_worker(SimulationWorker(
                    partial.config, partial=partial,
                    pages_dir=self.visualization_panel.pages_dir()))
                return
        self._clock_timer.stop()             # the run is over
        self.elapsed_label.hide()
        self._set_controls_enabled(True)
        self.run_button.setText(RUN_TEXT)
        self.run_button.setToolTip("")
        self.run_button.setEnabled(True)

    # ---- Closing ------------------------------------------------------------

    def closeEvent(self, event) -> None:
        """Stops a running simulation or waits for an export before closing.

        Closing while the worker thread runs would destroy the running
        QThread and end the process abnormally. Instead, after the user
        confirms, the run is cancelled and the window stays open until the
        thread finishes (at most one trial), then closes itself.
        """
        self.closing.emit(True)
        if self._export_job is not None:
            # Quitting now would kill the writer thread and delete the pages
            # being copied: close once the export ends (about a second).
            event.ignore()
            if not self._closing:
                self._closing = True
                self._log(
                    "The window closes when the export finishes...")
            return
        if self._thread is None:
            self.save_settings()
            _logger.info("Closing the window")
            event.accept()
            return
        event.ignore()
        if self._closing:
            return                                   # already stopping
        _logger.info("Asked to close the window during a run")
        if not self._worker.cancel_requested and not self._confirm_stop():
            self.closing.emit(False)
            _logger.info("The run goes on; the window stays open")
            return
        self._closing = True
        self._log(
            "Stopping the simulation; the window closes when the current "
            "trial ends...")
        self.cancel_run()

    def _confirm_stop(self) -> bool:
        answer = QMessageBox.question(
            self, "Simulation running",
            "A simulation is running. Stop it and quit?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        return answer == QMessageBox.Yes

    def _confirm_partial(self, n_done: int, n_requested: int) -> bool:
        answer = QMessageBox.question(
            self, "Simulation cancelled",
            f"Show results from the {n_done} completed trials "
            f"(of {n_requested})?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.Yes)
        return answer == QMessageBox.Yes

    def reset_settings(self) -> None:
        """Puts every setting back to its default.

        The default mission and IMU spec, 50 trials, dt = 0.1 s, baro aiding
        on, the Basic mechanization, oversampling off and every
        visualization checked. The results on screen stay. Does nothing
        while a run is active.
        """
        if self.is_running():
            return
        self.file_selector.reset()
        self.imu_spec_selector.reset()
        self.iterations_spinbox.reset()
        self.dt_spinbox.reset()
        self.baro_aiding_checkbox.setChecked(True)
        self.advanced_options.reset()
        self.visualization_options.reset()

    # ---- Remembered settings ----------------------------------------------

    def save_settings(self) -> None:
        """Saves the settings and the window geometry, for the next session.

        Does nothing when the window has no settings store.
        """
        store = self._settings
        if store is None:
            return
        config = self.current_config()
        store.setValue("trajectory", config["trajectory_path"] or "")
        store.setValue("imu_spec", config["imu_spec_path"] or "")
        store.setValue("n_iterations", config["n_iterations"])
        store.setValue("dt_s", config["dt_s"])
        store.setValue("baro_aiding", config["baro_aiding"])
        store.setValue("mechanization", config["mechanization"])
        store.setValue("oversample", config["oversample"] or 0)
        for key, checked in config["visualizations"].items():
            store.setValue(f"visualizations/{key}", checked)
        store.setValue("window/geometry", self.saveGeometry())
        store.sync()

    def restore_settings(self) -> None:
        """Restores the settings saved when the window last closed.

        Does nothing when the window has no settings store. A remembered
        mission or IMU spec that no longer exists, or no longer passes its
        check, leaves the default selected and is reported in the log. A
        value that can't be read keeps its default.
        """
        store = self._settings
        if store is None:
            return
        for key, selector, what in (
                ("trajectory", self.file_selector, "mission"),
                ("imu_spec", self.imu_spec_selector, "IMU spec")):
            path = str(store.value(key) or "")
            if path and not selector.select_path(path):
                problem = ("no longer exists" if not Path(path).is_file()
                           else f"is no longer a valid {what}")
                self._log(
                    f"The last {what}, {Path(path).name}, {problem}; "
                    f"using {selector.default_name()}.")
        if (n := _as_int(store.value("n_iterations"))) is not None:
            self.iterations_spinbox.setValue(n)          # clamped to its range
        if (dt := _as_float(store.value("dt_s"))) is not None:
            self.dt_spinbox.setValue(dt)
        if (baro := _as_bool(store.value("baro_aiding"))) is not None:
            self.baro_aiding_checkbox.setChecked(baro)
        if (mechanization := store.value("mechanization")) is not None:
            self.advanced_options.set_mechanization(str(mechanization))
        if (oversample := _as_int(store.value("oversample"))) is not None:
            self.advanced_options.set_oversample(oversample or None)
        store.beginGroup("visualizations")
        tabs = {key: _as_bool(store.value(key)) for key in store.childKeys()}
        store.endGroup()
        self.visualization_options.set_selected(
            {key: checked for key, checked in tabs.items() if checked is not None})
        geometry = store.value("window/geometry")
        if isinstance(geometry, QByteArray):
            self.restoreGeometry(geometry)

    def clear_results(self) -> None:
        """Removes the results, clears the log and resets the progress bar.

        The window then looks as it does on start, apart from the settings.
        Does nothing while a run is active.
        """
        if self.is_running():
            return
        self.last_result = None
        self._update_export_action()
        self.message_bar.clear()
        self.summary_cards.clear()
        self.visualization_panel.show_placeholder()
        self.log_view.clear()
        self._set_progress(0)
        self.stage_label.clear()

    def _set_progress(self, value: int, text: str = "%p%") -> None:
        self.progress_bar.setValue(value)
        self.progress_bar.setFormat(text)

    def _set_controls_enabled(self, enabled: bool) -> None:
        self.reset_settings_action.setEnabled(enabled)
        self.export_action.setEnabled(enabled and self.last_result is not None
                                      and self._export_job is None)
        for widget in (self.file_selector, self.imu_spec_selector,
                       self.iterations_spinbox, self.dt_spinbox,
                       self.baro_aiding_checkbox, self.advanced_options,
                       self.visualization_options, self.clear_button):
            widget.setEnabled(enabled)

    def _on_config_changed(self, *_args) -> None:
        self.configChanged.emit()


def _as_int(raw) -> int | None:
    try:
        return int(str(raw))
    except ValueError:
        return None


def _as_float(raw) -> float | None:
    try:
        value = float(str(raw))
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def _as_bool(raw) -> bool | None:
    return {"true": True, "false": False}.get(str(raw).lower())


def user_settings() -> QSettings:
    """The user's settings file, ``ins_sim/ins_sim.ini``.

    In the user's settings folder: ``%APPDATA%`` on Windows, ``~/.config``
    on Linux and macOS. INI rather than the Windows registry, so the file
    is easy to find and delete.
    """
    return QSettings(QSettings.Format.IniFormat, QSettings.Scope.UserScope,
                     "ins_sim", "ins_sim")
