"""Background simulation worker for the INS simulator GUI.

SimulationWorker runs the full trajectory -> Monte Carlo -> envelope
pipeline (the same one main.py drives headlessly) inside a QThread,
reporting progress and results back to the GUI thread via Qt signals.
Given a pages folder, it also builds the result pages there (see
ins_sim.gui.pages), so the GUI thread only has to show them.
"""

import logging
import shutil
import tempfile
import time
from concurrent.futures import Future, ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from PySide6.QtCore import QObject, Signal

from ins_sim.config import default_imu_spec_path
from ins_sim.config.checks import ConfigError
from ins_sim.evaluation.covariance import error_budget
from ins_sim.evaluation.errors import position_error
from ins_sim.gui.figures import horizontal_error_nm
from ins_sim.gui.pages import Page, selected_pages, write_pages
from ins_sim.gui.summary import Card, summary_cards
from ins_sim.evaluation.monte_carlo import (WORKER_CONTEXT, choose_n_workers,
                                           lower_process_priority, percentile_envelope,
                                           run_monte_carlo)
from ins_sim.navigation.strapdown import PRECISION_WITHOUT_OVERSAMPLING
from ins_sim.sensors.imu import load_imu_spec
from ins_sim.trajectory.kinematics import build_trajectory

NM = 1852.0

_logger = logging.getLogger(__name__)

#: Share of the progress bar for the trials; the pages fill the rest.
TRIALS_PERCENT = 90


@dataclass
class SimulationResult:
    """Everything a plotting layer needs from one completed Monte Carlo run."""

    truth: object
    est_r_lb_l: np.ndarray    # (n_trials, M, 3) position relative to start [m]
    est_euler_nb: np.ndarray  # (n_trials, M, 3) [roll, pitch, heading] [rad]
    est_L_b: np.ndarray       # (n_trials, M) latitude [rad]
    est_lambda_b: np.ndarray  # (n_trials, M) longitude [rad]
    est_v_eb_n: np.ndarray    # (n_trials, M, 3) NED velocity [m/s]
    est_h_b: np.ndarray       # (n_trials, M) height [m]
    delta_psi_nb_n: np.ndarray  # (n_trials, M, 3) attitude error, NED [rad]
    r95: np.ndarray           # (M,) 95th-pct 3D position-error envelope [m]
    n_trials: int
    config: dict = field(default_factory=dict)
    elapsed_s: float = 0.0
    budget: object = None     # ErrorBudget of the covariance analysis, or None
    pages: list[Page] | None = None   # the result pages, when the worker built them
    seed: int | None = None   # the run's random seed
    summary: list[Card] | None = None   # the cards above the tabs


@dataclass
class PartialRun:
    """The trials a run completed, enough to finish the run.

    A cancelled run hands one to the GUI; passing it to a new
    `SimulationWorker` as ``partial`` computes the envelope and the
    covariance analysis for these trials only.
    """

    truth: object
    spec: object
    mc: object                # MonteCarloResult holding the completed trials
    n_done: int
    n_requested: int
    config: dict
    elapsed_s: float
    budget: Future | None = None   # the covariance analysis, started with the trials
    seed: int = 42                 # the seed the trials were drawn with


class SimulationCancelled(Exception):
    """Raised inside the worker when a cancellation request is honoured.

    Its only argument is the PartialRun with the completed trials, or None.
    """


class SimulationWorker(QObject):
    """Runs the Monte Carlo pipeline off the GUI thread.

    Construct with the config dict from MainWindow.current_config(),
    move to a QThread, and invoke run() via the thread's started signal.
    With ``partial`` (from a cancelled run), it skips the trials and only
    finishes the run from the trials already completed. With
    ``pages_dir``, it then writes the result pages into a new ``run-*``
    folder inside it and lists them in ``SimulationResult.pages``.

    Signals:
        progress_updated (int): Percent complete, 0-100.
        log_message (str): Human-readable stage/progress lines.
        stage_changed (str): The stage the run is in, for the status bar,
            such as "Trial 37/50".
        simulation_finished (object): A SimulationResult on success.
        error_occurred (str): Error description on failure.
        simulation_cancelled (object): The run stopped after
            `request_cancel`. Carries a PartialRun with the completed
            trials, or None when no trial completed or the finishing stage
            was cancelled.
    """

    progress_updated = Signal(int)
    log_message = Signal(str)
    stage_changed = Signal(str)
    simulation_finished = Signal(object)
    error_occurred = Signal(str)
    simulation_cancelled = Signal(object)

    def __init__(self, config: dict, seed: int = 42, parent=None,
                 partial: PartialRun | None = None, pages_dir: Path | None = None):
        super().__init__(parent)
        self._config = config
        # Finishing a cancelled run keeps the seed its trials were drawn with.
        self._seed = partial.seed if partial is not None else seed
        self._partial = partial
        self._pages_dir = pages_dir
        self._cancel_requested = False

    @property
    def cancel_requested(self) -> bool:
        """True once `request_cancel` has been called."""
        return self._cancel_requested

    def request_cancel(self) -> None:
        """Asks the run to stop at the next checkpoint.

        Call it directly from the GUI thread: the worker's own thread is busy
        running the pipeline, so a queued signal would never be delivered.
        The run stops after the current trial, before the covariance
        analysis, or between two pages, and emits `simulation_cancelled`
        instead of a result.
        """
        self._cancel_requested = True

    def _log(self, text: str) -> None:
        """Sends a line to the log panel, and to the session's log.

        The session's log gets it here, not from the window, so that the
        line is in the file even if the app crashes right after.
        """
        _logger.info("%s", text)
        self.log_message.emit(text)

    def _log_settings(self) -> None:
        settings = ", ".join(f"{key}={value!r}" for key, value in self._config.items())
        if self._partial is not None:
            _logger.info("Finishing a cancelled run from its %d completed trials",
                         self._partial.n_done)
        _logger.info("Run settings: %s, seed=%s", settings, self._seed)

    def run(self) -> None:
        """Executes the pipeline, emitting signals along the way."""
        self._log_settings()
        try:
            run = self._partial if self._partial is not None else self._run_trials()
            result = self._finish(run)
        except SimulationCancelled as cancelled:
            _logger.info("The run stopped after the cancel request")
            self.simulation_cancelled.emit(cancelled.args[0])
            return
        except ConfigError as e:          # its message names the file and line
            _logger.exception("The run failed")
            self.error_occurred.emit(str(e))
            return
        except Exception as e:
            _logger.exception("The run failed")
            self.error_occurred.emit(f"{type(e).__name__}: {e}")
            return
        _logger.info("The run finished")
        self.simulation_finished.emit(result)

    def _run_trials(self) -> PartialRun:
        """Builds the truth and runs the trials.

        Raises:
            SimulationCancelled: When cancelled, carrying the completed
                trials (None when there are none).
        """
        start = time.monotonic()

        trajectory_path = self._config["trajectory_path"]
        if not trajectory_path:
            raise ValueError("No trajectory file selected")
        imu_spec_path = self._config.get("imu_spec_path") or str(default_imu_spec_path())
        dt = self._config.get("dt_s", 0.1)
        n_trials = self._config["n_iterations"]
        oversample = self._config.get("oversample")
        mechanization = self._config.get("mechanization", "basic")

        sampling = "" if oversample is None else f", truth oversampled {oversample}x"
        self.stage_changed.emit("Building the truth...")
        self._log(f"Loading trajectory: {Path(trajectory_path).name} "
                  f"(dt = {dt} s{sampling})")
        truth, _, _ = build_trajectory(str(trajectory_path), tau_i=dt,
                                       oversample=oversample)
        if self._cancel_requested:
            self._log(f"Cancelled after 0/{n_trials} trials.")
            raise SimulationCancelled(None)
        if mechanization == "precision" and oversample is None:
            self._log(f"Note: {PRECISION_WITHOUT_OVERSAMPLING}.")

        total_dist = np.sum(np.linalg.norm(np.diff(truth.r_lb_l, axis=0), axis=1))
        self._log(
            f"Trajectory: {total_dist/NM:.1f} nm, {truth.t[-1]/60:.1f} min, "
            f"{len(truth.t):,} samples")

        self._log(f"Loading IMU spec: {Path(imu_spec_path).name}")
        spec = load_imu_spec(str(imu_spec_path))

        baro_aiding = self._config.get("baro_aiding", True)
        if not baro_aiding:
            vertical = "free-inertial"
        elif spec.baro is None:
            vertical = "baro-damped, ideal barometer"
        else:
            vertical = "baro-damped"
        n_workers = choose_n_workers(n_trials, len(truth.t))
        budget = None
        if n_workers > 1:
            # The covariance analysis needs only the truth and the spec, so
            # it runs in a process of its own while the trials run. Shutting
            # the pool down at once still lets the submitted analysis finish.
            budget_pool = ProcessPoolExecutor(max_workers=1, mp_context=WORKER_CONTEXT,
                                              initializer=lower_process_priority)
            budget = budget_pool.submit(error_budget, truth, spec, baro_aiding=baro_aiding,
                                        step_s=max(dt, 1.0))
            budget_pool.shutdown(wait=False)
            self._log(f"Running the trials in {n_workers} processes, "
                      "and the covariance analysis alongside them.")
        self._log(f"Running {n_trials} Monte Carlo trials "
                  f"({mechanization} mechanization, "
                  f"{vertical} vertical channel)...")
        self.stage_changed.emit(f"Trial 0/{n_trials}")
        mc = run_monte_carlo(
            truth, spec, n_trials=n_trials, seed=self._seed,
            progress_callback=self._on_progress, baro_aiding=baro_aiding,
            mechanization=mechanization,
            should_stop=lambda: self._cancel_requested, n_workers=n_workers)
        n_done = mc.est_L_b.shape[0]
        run = PartialRun(truth=truth, spec=spec, mc=mc, n_done=n_done,
                         n_requested=n_trials, config=dict(self._config),
                         elapsed_s=time.monotonic() - start, budget=budget,
                         seed=self._seed)
        if self._cancel_requested:          # also during the last trial
            self._log(f"Cancelled after {n_done}/{n_trials} trials.")
            raise SimulationCancelled(run if n_done else None)
        return run

    def _finish(self, run: PartialRun) -> SimulationResult:
        """Computes the error envelope and the covariance analysis."""
        start = time.monotonic()
        truth, mc = run.truth, run.mc
        if run.n_done < run.n_requested:
            self._log(f"Showing results from {run.n_done} of "
                      f"{run.n_requested} trials.")
        delta_r_eb_n = position_error(mc.est_L_b, mc.est_lambda_b, mc.est_h_b,
                                      truth.L_b, truth.lambda_b, truth.h_b)
        r95 = percentile_envelope(delta_r_eb_n, q=95)

        if self._cancel_requested:
            self._log("Cancelled before the covariance analysis.")
            raise SimulationCancelled(None)
        if run.budget is None:
            self.stage_changed.emit("Covariance analysis...")
            self._log("Running the covariance analysis...")
            budget = error_budget(truth, run.spec,
                                  baro_aiding=run.config.get("baro_aiding", True),
                                  step_s=max(run.config.get("dt_s", 0.1), 1.0))
        else:
            budget = self._wait_for(run.budget)
        self._log(
            f"Predicted CEP at the end: {budget.total.cep[-1] / NM:.2f} NM")

        elapsed = run.elapsed_s + time.monotonic() - start
        self._log(
            f"Computed in {elapsed:.1f} s — 95th-pct error "
            f"start: {r95[0]:.3f} m, end: {r95[-1]:.1f} m")

        result = SimulationResult(
            truth=truth, **mc._asdict(), r95=r95,
            n_trials=run.n_done, config=run.config, elapsed_s=elapsed,
            budget=budget, seed=self._seed)
        if self._pages_dir is not None:
            result.pages = self._write_pages(result, delta_r_eb_n)
            result.elapsed_s = run.elapsed_s + time.monotonic() - start
            self._log(f"Plots ready after {result.elapsed_s:.1f} s.")
        result.summary = summary_cards(
            result, horizontal_error_nm(result, delta_r_eb_n))
        self.progress_updated.emit(100)
        return result

    def _write_pages(self, result: SimulationResult, delta_r_eb_n) -> list[Page]:
        """Builds the result pages into a new folder inside the pages folder.

        Creates no folder when no page is selected.

        Raises:
            SimulationCancelled: When cancelled between two pages; the
                folder is then deleted.
        """
        if not selected_pages(result):
            return []
        self._log("Drawing the plots...")
        directory = Path(tempfile.mkdtemp(prefix="run-", dir=self._pages_dir))

        def on_page(done: int, total: int) -> None:
            self.progress_updated.emit(
                TRIALS_PERCENT + done * (100 - TRIALS_PERCENT) // total)
            if done < total:
                self.stage_changed.emit(f"Drawing the plots ({done + 1}/{total})...")

        n_pages = len(selected_pages(result))
        self.stage_changed.emit(f"Drawing the plots (1/{n_pages})...")

        try:
            pages = write_pages(result, directory, delta_r_eb_n, on_page=on_page,
                                should_stop=lambda: self._cancel_requested)
            if self._cancel_requested:
                self._log("Cancelled while drawing the plots.")
                raise SimulationCancelled(None)
        except BaseException:
            shutil.rmtree(directory, ignore_errors=True)
            raise
        return pages

    def _wait_for(self, budget: Future):
        """The covariance analysis started with the trials, once it has finished.

        Raises:
            SimulationCancelled: When cancelled while waiting.
        """
        if not budget.done():
            self.stage_changed.emit("Waiting for the covariance analysis...")
            self._log("Waiting for the covariance analysis...")
        while True:
            try:
                return budget.result(timeout=0.1)
            except TimeoutError:
                if self._cancel_requested:
                    self._log("Cancelled before the covariance analysis finished.")
                    raise SimulationCancelled(None) from None

    def _on_progress(self, n_done: int, n_total: int) -> None:
        self.progress_updated.emit(n_done * TRIALS_PERCENT // n_total)
        self.stage_changed.emit(f"Trial {n_done}/{n_total}")
        if logs_trial(n_done, n_total):
            self._log(f"Trial {n_done}/{n_total} complete")


def logs_trial(n_done: int, n_total: int) -> bool:
    """True when trial ``n_done`` of ``n_total`` gets a line in the log.

    A line is written each time the count crosses another tenth of the run,
    so a run logs at most 10 trial lines; a run of 10 trials or fewer logs
    every trial.
    """
    return 10 * n_done // n_total > 10 * (n_done - 1) // n_total
