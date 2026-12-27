"""Worker processes end by themselves when the app is killed (#301)."""

import os
import subprocess
import sys
import time

# Runs far more trials than it gets time for, and prints the workers' process ids once they work.
# The second pool stands for the covariance analysis, which the GUI runs in a
# process of its own.
_APP = """
import multiprocessing, sys
from concurrent.futures import ProcessPoolExecutor
from ins_sim.config import default_imu_spec_path, default_trajectory_path
from ins_sim.evaluation.monte_carlo import WORKER_CONTEXT, init_worker, run_monte_carlo
from ins_sim.sensors.imu import load_imu_spec
from ins_sim.trajectory.kinematics import build_trajectory

def report(n_done, n_total):
    if n_done == 5:
        print(*[p.pid for p in multiprocessing.active_children()], flush=True)

truth, _, _ = build_trajectory(str(default_trajectory_path()), tau_i=5.0)
pool = ProcessPoolExecutor(1, mp_context=WORKER_CONTEXT, initializer=init_worker)
pool.submit(abs, -1).result()
run_monte_carlo(truth, load_imu_spec(str(default_imu_spec_path())), n_trials=1000,
                seed=1, n_workers=2, progress_callback=report)
"""

if sys.platform == "win32":
    import ctypes
    from ctypes import wintypes

    _kernel32 = ctypes.WinDLL("kernel32")
    _kernel32.OpenProcess.restype = wintypes.HANDLE
    _kernel32.WaitForSingleObject.argtypes = (wintypes.HANDLE, wintypes.DWORD)
    _kernel32.TerminateProcess.argtypes = (wintypes.HANDLE, wintypes.UINT)
    _kernel32.CloseHandle.argtypes = (wintypes.HANDLE,)

    class _Process:
        """Another process. The handle keeps Windows from reusing its id."""

        def __init__(self, pid: int):
            synchronize, terminate = 0x00100000, 0x0001
            self._handle = _kernel32.OpenProcess(synchronize | terminate, False, pid)
            assert self._handle, f"no process {pid}"

        def is_running(self) -> bool:
            wait_timeout = 0x102
            return _kernel32.WaitForSingleObject(self._handle, 0) == wait_timeout

        def kill(self) -> None:
            _kernel32.TerminateProcess(self._handle, 1)

        def close(self) -> None:
            _kernel32.CloseHandle(self._handle)
else:
    import signal

    class _Process:
        """Another process."""

        def __init__(self, pid: int):
            self._pid = pid
            assert self.is_running(), f"no process {pid}"

        def is_running(self) -> bool:
            try:
                os.kill(self._pid, 0)
            except ProcessLookupError:
                return False
            return True

        def kill(self) -> None:
            try:
                os.kill(self._pid, signal.SIGKILL)
            except ProcessLookupError:           # it has just ended
                pass

        def close(self) -> None:
            pass


def test_workers_end_when_the_app_is_killed():
    app = subprocess.Popen([sys.executable, "-c", _APP], stdout=subprocess.PIPE, text=True)
    workers = []
    try:
        workers = [_Process(int(pid)) for pid in app.stdout.readline().split()]
        assert len(workers) == 3
        assert all(w.is_running() for w in workers)

        app.kill()
        app.wait(timeout=10)

        deadline = time.monotonic() + 10
        while any(w.is_running() for w in workers) and time.monotonic() < deadline:
            time.sleep(0.05)
        assert not any(w.is_running() for w in workers)
    finally:
        app.kill()
        for worker in workers:
            if worker.is_running():
                worker.kill()
            worker.close()
        app.stdout.close()
        app.wait(timeout=10)
