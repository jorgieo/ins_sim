"""Monte Carlo evaluation: many independent runs of the noisy IMU and the navigator.

`run_monte_carlo` repeats the sensor-error draw and the strapdown
navigation for a number of trials and collects every trial's estimates and
attitude error. The spread across trials is the simulator's measure of
navigation performance; `percentile_envelope` summarizes it as a
position-error percentile over time. See the
[Monte Carlo evaluation][monte-carlo-evaluation] theory page.
"""

import multiprocessing
import os
import sys
import threading
from collections.abc import Callable
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait
from typing import TYPE_CHECKING, Literal, NamedTuple

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from ins_sim.evaluation.errors import attitude_errors
from ins_sim.sensors.baro import generate_baro_samples
from ins_sim.sensors.imu import (IMUSpec, draw_initial_misalignment,
                                 generate_imu_samples)
from ins_sim.navigation.strapdown import NavState, strapdown_navgrade

if TYPE_CHECKING:
    from ins_sim.trajectory.kinematics import TruthTrajectory


class MonteCarloResult(NamedTuple):
    """Navigation estimates and attitude errors from every Monte Carlo trial.

    Velocity and position errors are formed from these estimates with
    `ins_sim.evaluation.errors.velocity_errors` and `position_errors`.

    Attributes:
        est_r_lb_l: Estimated position relative to the start point, per
            trial, shape (n_trials, M, 3) [m]. Used to draw tracks.
        est_euler_nb: Estimated Euler angles [roll, pitch, heading], per
            trial, shape (n_trials, M, 3) [rad].
        est_L_b: Estimated geodetic latitude, per trial, shape
            (n_trials, M) [rad].
        est_lambda_b: Estimated longitude, per trial, shape
            (n_trials, M) [rad].
        est_v_eb_n: Estimated velocity resolved in NED, per trial, shape
            (n_trials, M, 3) [m/s].
        est_h_b: Estimated geodetic height, per trial, shape
            (n_trials, M) [m].
        delta_psi_nb_n: Attitude error (North tilt, East tilt, Down/heading),
            resolved in NED, per trial, shape (n_trials, M, 3) [rad]. For a
            truth in wander axes, resolved in those: the first two are the
            tilts about its x and y axes.
    """

    est_r_lb_l: np.ndarray
    est_euler_nb: np.ndarray
    est_L_b: np.ndarray
    est_lambda_b: np.ndarray
    est_v_eb_n: np.ndarray
    est_h_b: np.ndarray
    delta_psi_nb_n: np.ndarray


def run_monte_carlo(truth: "TruthTrajectory", spec: IMUSpec,
                    n_trials: int, seed: int = 0,
                    progress_callback: Callable[[int, int], None] | None = None,
                    baro_aiding: bool = True,
                    mechanization: Literal["basic", "precision"] = "basic",
                    should_stop: Callable[[], bool] | None = None,
                    n_workers: int | None = 1,
                    ) -> MonteCarloResult:
    """Runs n_trials independent noisy-IMU strapdown realizations.

    Each trial has its own random stream, spawned from `seed`, and each
    error source within a trial (initial alignment, IMU, barometer) draws
    from its own child stream. A trial's draws therefore do not depend on `n_trials`, and
    changing one error source's parameters leaves the other sources'
    realizations unchanged (common random numbers).

    The navigator runs in the frame the truth was flown in, so a truth in
    wander axes can start at a pole or cross one.

    Args:
        truth: Truth trajectory exposing t, tau_i, L_b, lambda_b, h_b,
            v_eb_n, C_b_n, omega_ib_b and f_ib_b.
        spec: IMU error-parameter set used to generate noisy samples.
        n_trials: Number of independent Monte Carlo trials.
        seed: Seed for the master random generator. Defaults to 0.
        progress_callback: Optional callable invoked as
            progress_callback(n_done, n_trials) after each trial
            completes. Defaults to None (no reporting).
        baro_aiding: When True the strapdown runs with the baro-damped
            vertical channel, aided by a barometer with the errors in
            `spec.baro` (the true height when `spec.baro` is None); when
            False the vertical channel is free-inertial and diverges.
            Defaults to True.
        mechanization: Strapdown update, "basic" or "precision"; see
            `strapdown_navgrade`. Defaults to "basic".
        should_stop: Optional callable checked between trials; when it
            returns True, no further trial starts, the trials already
            running finish, and the run returns the trials completed
            so far, in trial order. Because each trial has its own random
            stream, each of them equals the same trial of a full run.
            Defaults to None (run all trials).
        n_workers: Number of worker processes that run trials in parallel.
            1 runs them one after another in this process, with no start-up
            cost; None lets `choose_n_workers` decide, which uses every CPU
            core for runs long enough to repay starting the workers. The
            results are the same for any number of workers. Defaults to 1.

    Returns:
        MonteCarloResult: estimates and attitude errors for every completed
            trial: `n_trials` of them, or fewer when `should_stop` ended the
            run early.

    Examples:
        >>> from ins_sim.evaluation.monte_carlo import run_monte_carlo
        >>> from ins_sim.sensors.imu import IMUSpec
        >>> from ins_sim.trajectory.kinematics import TruthTrajectory
        >>> from ins_sim.trajectory.spline import NEDSplinePath
        >>> path = NEDSplinePath([[0.0, 0.0, 0.0], [3000.0, 1000.0, -50.0]])
        >>> truth = TruthTrajectory.from_spline(path, speed=150.0, tau_i=0.1)
        >>> mc = run_monte_carlo(truth, IMUSpec(), n_trials=3, seed=1)
        >>> mc.est_L_b.shape == (3, len(truth.t))
        True
    """
    # One seed sequence per trial, the same streams as
    # default_rng(seed).spawn(n_trials). Seed sequences, unlike generators,
    # keep their spawning lineage when pickled for a worker process.
    trial_seeds = np.random.SeedSequence(seed).spawn(n_trials)
    options = dict(baro_aiding=baro_aiding, mechanization=mechanization)
    if n_workers is None:
        n_workers = choose_n_workers(n_trials, len(truth.t))
    n_workers = max(1, min(n_workers, n_trials, _MAX_WORKERS))

    M = len(truth.t)
    result = MonteCarloResult(
        est_r_lb_l=np.zeros((n_trials, M, 3)), est_euler_nb=np.zeros((n_trials, M, 3)),
        est_L_b=np.zeros((n_trials, M)), est_lambda_b=np.zeros((n_trials, M)),
        est_v_eb_n=np.zeros((n_trials, M, 3)), est_h_b=np.zeros((n_trials, M)),
        delta_psi_nb_n=np.zeros((n_trials, M, 3)))
    done_trials: list[int] = []

    def completed(i: int, trial: tuple[np.ndarray, ...]) -> None:
        for field, values in zip(result, trial):
            field[i] = values
        done_trials.append(i)
        if progress_callback is not None:
            progress_callback(len(done_trials), n_trials)

    if n_workers == 1:
        for i, trial_seed in enumerate(trial_seeds):
            if should_stop is not None and should_stop():
                break
            completed(i, _run_trial(truth, spec, trial_seed, **options))
    else:
        with ProcessPoolExecutor(max_workers=n_workers, mp_context=WORKER_CONTEXT,
                                 initializer=_init_worker,
                                 initargs=(truth, spec, options)) as pool:
            # At most n_workers trials in flight: the executor marks queued
            # trials as running once they reach its call queue, where they can
            # no longer be cancelled, so a stop would also wait for those.
            to_submit = iter(enumerate(trial_seeds))
            in_flight: set = set()
            stopped = False
            try:
                while True:
                    stopped = stopped or (should_stop is not None and should_stop())
                    while not stopped and len(in_flight) < n_workers:
                        trial = next(to_submit, None)
                        if trial is None:
                            break
                        in_flight.add(pool.submit(_worker_trial, *trial))
                    if not in_flight:
                        break
                    done, in_flight = wait(in_flight, timeout=_POLL_S,
                                           return_when=FIRST_COMPLETED)
                    for future in sorted(done, key=_trial_index):
                        completed(*future.result())
            except BaseException:
                pool.shutdown(wait=True, cancel_futures=True)
                raise

    if len(done_trials) == n_trials:
        return result
    kept = sorted(done_trials)                # stopped early: the completed trials
    return MonteCarloResult(*(field[kept] for field in result))


#: Trial-samples (trials × truth samples) from which `choose_n_workers`
#: runs trials in parallel: about 20 s of serial work. Each worker process
#: spends a second or two importing numpy and scipy before its first trial,
#: so shorter runs finish sooner serially.
PARALLEL_MIN_SAMPLES = 1_000_000


def choose_n_workers(n_trials: int, n_samples: int) -> int:
    """Number of worker processes worth starting for a run.

    Args:
        n_trials: Number of Monte Carlo trials.
        n_samples: Samples per trial, `len(truth.t)`.

    Returns:
        int: Every CPU core when the run has at least
            `PARALLEL_MIN_SAMPLES` trial-samples, else 1 (serial).

    Examples:
        >>> from ins_sim.evaluation.monte_carlo import choose_n_workers
        >>> choose_n_workers(10, 4791)          # 10 trials at a 1 s step
        1
    """
    if n_trials * n_samples < PARALLEL_MIN_SAMPLES:
        return 1
    return max(1, min(os.cpu_count() or 1, n_trials, _MAX_WORKERS))


#: How worker processes start, on every platform: each is a fresh
#: interpreter that receives the truth, the spec and the options pickled
#: (#124). Linux's default, ``fork``, copies the parent mid-flight, and the
#: app starts its pools from a worker thread while Qt's threads run, so a
#: forked child could inherit a lock no thread will release and deadlock.
#: In the frozen app, `multiprocessing.freeze_support()` in launcher.py
#: turns a started copy of the executable into a worker.
WORKER_CONTEXT = multiprocessing.get_context("spawn")

# ProcessPoolExecutor accepts at most 61 workers on Windows.
_MAX_WORKERS = 61 if sys.platform == "win32" else 1_000_000


def lower_process_priority() -> None:
    """Runs the calling process below normal priority.

    Worker processes call it when they start, so that a long run uses the
    idle CPU time without starving the app's window, which would otherwise
    stop repainting while every core runs trials.
    """
    try:
        if sys.platform == "win32":
            import ctypes
            from ctypes import wintypes
            BELOW_NORMAL_PRIORITY_CLASS = 0x4000
            kernel32 = ctypes.WinDLL("kernel32")
            # A HANDLE is pointer-sized: without these, ctypes truncates it.
            kernel32.GetCurrentProcess.restype = wintypes.HANDLE
            kernel32.SetPriorityClass.argtypes = (wintypes.HANDLE, wintypes.DWORD)
            kernel32.SetPriorityClass(kernel32.GetCurrentProcess(),
                                      BELOW_NORMAL_PRIORITY_CLASS)
        else:
            os.nice(5)
    except (AttributeError, OSError):    # not permitted: run at normal priority
        pass


def init_worker() -> None:
    """Prepares a worker process; every pool's initializer calls it.

    Lowers its priority, and makes it end when the process that started it
    is gone. Without that, the workers of an app that crashed or was killed
    would stay for good: each waits for work on a queue whose sending end it
    also holds, so the queue never closes (#301).
    """
    lower_process_priority()
    parent = multiprocessing.parent_process()
    if parent is not None:
        threading.Thread(target=_exit_with, args=(parent,), daemon=True,
                         name="exit with the app").start()


def _exit_with(parent) -> None:
    parent.join()
    # Not sys.exit, which would end only this thread. Nobody is left to
    # receive the results, and a worker has nothing to save.
    os._exit(1)


# Seconds between checks of should_stop while waiting for parallel trials.
_POLL_S = 0.1

# A worker process's copy of the truth, the IMU spec and the run options,
# received once through the pool's initializer instead of with every trial.
_worker_state: dict = {}


def _init_worker(truth: "TruthTrajectory", spec: IMUSpec, options: dict) -> None:
    init_worker()
    _worker_state.update(truth=truth, spec=spec, options=options)


def _worker_trial(i: int, trial_seed: np.random.SeedSequence
                  ) -> tuple[int, tuple[np.ndarray, ...]]:
    state = _worker_state
    return i, _run_trial(state["truth"], state["spec"], trial_seed, **state["options"])


def _trial_index(future) -> int:
    """Index of a finished trial's future, so that completions are reported in order."""
    return future.result()[0]


def _run_trial(truth: "TruthTrajectory", spec: IMUSpec, trial_seed: np.random.SeedSequence,
               baro_aiding: bool, mechanization: str) -> tuple[np.ndarray, ...]:
    """Runs one trial and returns its fields of `MonteCarloResult`, in order."""
    C_b_n0 = truth.C_b_n[0]
    trial_rng = np.random.default_rng(trial_seed)
    # --8<-- [start:trial]
    rng_alignment, rng_imu, rng_baro = trial_rng.spawn(3)
    # Per-trial initial-alignment error delta_psi_nb^n: small NED tilts
    # plus an azimuth error, applied to the truth attitude (zero-mean
    # draws; exact truth initialization when the alignment stds are 0).
    delta_psi_nb_n0 = draw_initial_misalignment(spec, rng_alignment)
    est_C_b_n0 = Rot.from_rotvec(delta_psi_nb_n0) * C_b_n0
    init_state = NavState(
        truth.L_b[0], truth.lambda_b[0], truth.h_b[0],
        truth.v_eb_n[0].copy(),
        est_C_b_n0.as_quat(), # pyright: ignore[reportCallIssue]
    )
    meas_omega_ib_b, meas_f_ib_b = generate_imu_samples(truth, spec, rng_imu)
    if not baro_aiding:
        meas_h_b = None                                  # free-inertial
    elif spec.baro is None:
        meas_h_b = truth.h_b                             # ideal barometer
    else:
        meas_h_b = generate_baro_samples(truth, spec.baro, rng_baro)
    nav = strapdown_navgrade(
        meas_omega_ib_b, meas_f_ib_b, init_state, truth.tau_i,
        meas_h_b=meas_h_b, mechanization=mechanization,
        nav_frame=getattr(truth, "nav_frame", "ned"))
    # --8<-- [end:trial]
    est_C_b_n = Rot.from_quat(nav.q_b_n)
    delta_psi_nb_n = attitude_errors(truth, est_C_b_n, nav.L_b, nav.lambda_b)
    # as_euler('ZYX') → [psi, theta, phi]; reverse to [phi, theta, psi]
    est_euler_nb = est_C_b_n.as_euler('ZYX')[:, ::-1]
    return (nav.r_lb_l, est_euler_nb, nav.L_b, nav.lambda_b, nav.v_eb_n, nav.h_b,
            delta_psi_nb_n)


def percentile_envelope(delta_r_eb_n: np.ndarray, q: float = 95) -> np.ndarray:
    """Computes the per-time-step q-th percentile of 3D position error magnitude.

    Args:
        delta_r_eb_n: Position error per trial (see
            `ins_sim.evaluation.errors.position_error`), shape
            (n_trials, M, 3) [m].
        q: Percentile to compute, in [0, 100]. Defaults to 95.

    Returns:
        numpy.ndarray: q-th percentile of the 3D error magnitude across
            trials at each time step, shape (M,) [m].

    Examples:
        Five trials whose errors are 1 to 5 m at every sample:

        >>> import numpy as np
        >>> from ins_sim.evaluation.monte_carlo import percentile_envelope
        >>> delta_r = np.zeros((5, 2, 3))
        >>> delta_r[:, :, 0] = np.arange(1.0, 6.0)[:, None]
        >>> [float(x) for x in percentile_envelope(delta_r, q=50)]
        [3.0, 3.0]
    """
    # --8<-- [start:percentile]
    return np.percentile(np.linalg.norm(delta_r_eb_n, axis=2), q, axis=0)
    # --8<-- [end:percentile]


def tube_envelopes(delta_r_eb_n: np.ndarray, q: float = 95) -> tuple[np.ndarray, np.ndarray]:
    """Per-time-step q-th percentiles of the horizontal and the vertical error.

    The 3D error tube is an ellipse with these half-axes: the horizontal
    error (kilometres after an hour) and the vertical error (metres with
    baro aiding) differ too much to share one radius.

    Args:
        delta_r_eb_n: Position error per trial, shape (n_trials, M, 3) [m].
        q: Percentile to compute, in [0, 100]. Defaults to 95.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: The horizontal and the
            vertical envelope, each shape (M,) [m].

    Examples:
        >>> import numpy as np
        >>> from ins_sim.evaluation.monte_carlo import tube_envelopes
        >>> delta_r = np.zeros((5, 1, 3))
        >>> delta_r[:, 0] = [[3.0, 4.0, -1.0]] * 5
        >>> [float(e[0]) for e in tube_envelopes(delta_r)]
        [5.0, 1.0]
    """
    horizontal = np.percentile(np.linalg.norm(delta_r_eb_n[:, :, :2], axis=2), q, axis=0)
    vertical = np.percentile(np.abs(delta_r_eb_n[:, :, 2]), q, axis=0)
    return horizontal, vertical


def tube_rings(r_lb_l: np.ndarray, half_width: np.ndarray, half_height: np.ndarray,
               n_circle: int = 24, closed: bool = False) -> np.ndarray:
    """The elliptical cross-sections of the error tube around a track.

    Each ring is an ellipse centred on the track: ``half_width`` along the
    horizontal normal to the track, ``half_height`` along the local
    vertical. Where the track has no horizontal direction (standing still
    or climbing straight up), the last horizontal normal is kept.

    Args:
        r_lb_l: Track in local-level NED, shape (M, 3).
        half_width: Horizontal half-axis per sample, shape (M,), in the
            units of r_lb_l.
        half_height: Vertical half-axis per sample, shape (M,), same units.
        n_circle: Points per ring. Defaults to 24.
        closed: Repeat the first point at the end of each ring, as a
            surface plot needs. Defaults to False.

    Returns:
        numpy.ndarray: Ring points in NED, shape (M, n_circle, 3).

    Examples:
        A level track heading north, 2 wide and 0.5 high:

        >>> import numpy as np
        >>> from ins_sim.evaluation.monte_carlo import tube_rings
        >>> track = np.array([[0.0, 0, 0], [1.0, 0, 0]])
        >>> rings = tube_rings(track, np.full(2, 2.0), np.full(2, 0.5), n_circle=4)
        >>> np.round(rings[0], 6).tolist()
        [[0.0, 2.0, 0.0], [0.0, 0.0, -0.5], [0.0, -2.0, 0.0], [0.0, 0.0, 0.5]]
    """
    up = np.array([0.0, 0.0, -1.0])                      # NED: up is -D
    normal = np.cross(np.gradient(r_lb_l, axis=0), up)   # horizontal, normal to the track
    norm = np.linalg.norm(normal, axis=1)
    valid = norm > 1e-9 * max(norm.max(), 1e-300)
    if not valid.any():
        normal = np.tile([0.0, 1.0, 0.0], (len(r_lb_l), 1))
    else:
        # Rows with no horizontal direction take the last valid normal
        # (the first valid one before it).
        idx = np.maximum.accumulate(np.where(valid, np.arange(len(valid)), 0))
        idx[:np.argmax(valid)] = np.argmax(valid)
        normal = normal[idx] / norm[idx, None]

    th = np.linspace(0.0, 2 * np.pi, n_circle, endpoint=closed)
    c, s = np.cos(th), np.sin(th)
    return (r_lb_l[:, None, :]
            + half_width[:, None, None] * c[None, :, None] * normal[:, None, :]
            + half_height[:, None, None] * s[None, :, None] * up[None, None, :])
