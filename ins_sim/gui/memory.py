"""Estimating the memory a run's results will need, before the run starts.

Qt-free, like ins_sim.gui.pages, so the tests can check it without Qt. A
run keeps 15 float64 values per sample per trial (position, Euler angles,
latitude, longitude, height, velocity and attitude error), so its results
grow as trials x samples. The window asks before starting a run whose
results would need more than half of the computer's physical memory.
"""

import ctypes
import os
import sys

from ins_sim.trajectory.kinematics import build_trajectory

#: Bytes the results keep per sample per trial: 15 float64 values.
BYTES_PER_SAMPLE = 15 * 8

#: The share of physical memory above which the window asks first.
CONFIRM_ABOVE = 0.5

#: The time step of the quick build that measures a mission's duration [s].
_COARSE_DT = 1.0


def result_bytes(n_trials: int, n_samples: int) -> int:
    """The memory a run's per-trial result arrays need [bytes].

    >>> result_bytes(50, 47_967) / 1e9
    0.2878...
    """
    return n_trials * n_samples * BYTES_PER_SAMPLE


def mission_samples(path: str, dt: float) -> int:
    """The number of samples a mission has at time step ``dt``.

    Builds the mission once at a coarse 1 s step (about 0.1 s of work) and
    divides its duration by ``dt``. The full build's duration differs by a
    fraction of a percent.
    """
    truth, _, _ = build_trajectory(str(path), tau_i=max(dt, _COARSE_DT))
    return int(truth.t[-1] / dt) + 1


def physical_memory() -> int | None:
    """The computer's physical memory [bytes], or None when it can't be read."""
    if sys.platform == "win32":
        class _MemoryStatus(ctypes.Structure):
            _fields_ = [("dwLength", ctypes.c_ulong), ("dwMemoryLoad", ctypes.c_ulong),
                        ("ullTotalPhys", ctypes.c_ulonglong),
                        ("ullAvailPhys", ctypes.c_ulonglong),
                        ("ullTotalPageFile", ctypes.c_ulonglong),
                        ("ullAvailPageFile", ctypes.c_ulonglong),
                        ("ullTotalVirtual", ctypes.c_ulonglong),
                        ("ullAvailVirtual", ctypes.c_ulonglong),
                        ("ullAvailExtendedVirtual", ctypes.c_ulonglong)]

        status = _MemoryStatus()
        status.dwLength = ctypes.sizeof(status)
        if not ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(status)):
            return None
        return int(status.ullTotalPhys)
    try:
        return os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES")
    except (AttributeError, ValueError, OSError):
        return None


def needs_confirmation(needed: int, total: int | None) -> bool:
    """True when ``needed`` bytes are more than half of ``total``.

    False when the computer's memory is unknown.

    >>> needs_confirmation(9 * 2**30, 16 * 2**30)
    True
    >>> needs_confirmation(2**30, None)
    False
    """
    return total is not None and needed > CONFIRM_ABOVE * total


def format_gb(n_bytes: int) -> str:
    """A memory size for a message, such as "0.29 GB" or "58 GB".

    >>> format_gb(287_802_000), format_gb(57_600_000_000)
    ('0.29 GB', '58 GB')
    """
    gb = n_bytes / 1e9
    return f"{gb:.2f} GB" if gb < 10 else f"{gb:.0f} GB"
