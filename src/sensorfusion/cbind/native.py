"""Load the C filter DLL and expose the filters through the Python interface.

The C structs are mirrored as :class:`ctypes.Structure` so state lives in C; the
wrapper classes subclass :class:`~sensorfusion.filters.base.AttitudeFilter`, so
the C filters drop into the engine, the visualizer, and the benchmark exactly
like the pure-Python ones — the only difference is where the arithmetic runs.
"""

from __future__ import annotations

import ctypes
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

from ..filters.base import AttitudeFilter

_REPO_ROOT = Path(__file__).resolve().parents[3]
_C_DIR = _REPO_ROOT / "c"
_DLL_PATH = _C_DIR / "build" / ("sensorfusion.dll" if os.name == "nt" else "libsensorfusion.so")

_C_DOUBLE_P = ctypes.POINTER(ctypes.c_double)


# ---- ctypes mirrors of the C structs (layout must match sensorfusion.h) ----
class _Comp(ctypes.Structure):
    _fields_ = [("q", ctypes.c_double * 4),
                ("alpha", ctypes.c_double),
                ("accel_reject", ctypes.c_double)]


class _Madgwick(ctypes.Structure):
    _fields_ = [("q", ctypes.c_double * 4),
                ("beta", ctypes.c_double)]


class _EKF(ctypes.Structure):
    _fields_ = [("q", ctypes.c_double * 4),
                ("P", ctypes.c_double * 16),
                ("process_var", ctypes.c_double),
                ("accel_var", ctypes.c_double)]


_lib: ctypes.CDLL | None = None


# Common locations for a 64-bit MinGW-w64 gcc on Windows (the on-PATH MinGW.org
# build is often 32-bit and unusable from 64-bit Python, so we probe explicitly).
_GCC_CANDIDATES = [
    r"C:\msys64\ucrt64\bin\gcc.exe",
    r"C:\msys64\mingw64\bin\gcc.exe",
    r"C:\mingw64\bin\gcc.exe",
    r"C:\TDM-GCC-64\bin\gcc.exe",
    "gcc",  # whatever is on PATH, validated below
]

_SRCS = ["complementary.c", "madgwick.c", "ekf.c"]


def _is_x86_64_gcc(gcc: str) -> bool:
    try:
        out = subprocess.run([gcc, "-dumpmachine"], capture_output=True, text=True)
        return out.returncode == 0 and "x86_64" in out.stdout
    except Exception:
        return False


def _find_gcc() -> str | None:
    """Return a 64-bit gcc path/command, or None."""
    for cand in _GCC_CANDIDATES:
        if cand == "gcc" or Path(cand).exists():
            if _is_x86_64_gcc(cand):
                return cand
    return None


def _build_with_gcc(gcc: str) -> subprocess.CompletedProcess:
    _DLL_PATH.parent.mkdir(parents=True, exist_ok=True)
    # MSYS2 toolchains need their bin dir on PATH to find cc1/support DLLs.
    env = os.environ.copy()
    bin_dir = str(Path(gcc).parent) if gcc != "gcc" else ""
    if bin_dir:
        env["PATH"] = bin_dir + os.pathsep + env.get("PATH", "")
    cmd = [
        gcc, "-O3", "-ffast-math", "-shared", "-static", "-static-libgcc",
        "-o", str(_DLL_PATH),
        *[str(_C_DIR / s) for s in _SRCS],
    ]
    return subprocess.run(cmd, capture_output=True, text=True, env=env)


def ensure_built(force: bool = False) -> Path:
    """Build the DLL if needed and return its path. Raises on build failure.

    Prefers a 64-bit MinGW-w64 gcc (self-contained, no Windows SDK needed); on
    Windows falls back to MSVC via ``c/build.bat`` if no suitable gcc is found.
    """
    if _DLL_PATH.exists() and not force:
        return _DLL_PATH

    gcc = _find_gcc()
    if gcc is not None:
        result = _build_with_gcc(gcc)
    elif os.name == "nt":
        result = subprocess.run(
            ["cmd", "/c", str(_C_DIR / "build.bat")], capture_output=True, text=True
        )
    else:  # POSIX without gcc on PATH: try cc.
        _DLL_PATH.parent.mkdir(parents=True, exist_ok=True)
        result = subprocess.run(
            ["cc", "-O3", "-ffast-math", "-fPIC", "-shared",
             *[str(_C_DIR / s) for s in _SRCS], "-lm", "-o", str(_DLL_PATH)],
            capture_output=True, text=True,
        )

    if result.returncode != 0 or not _DLL_PATH.exists():
        raise RuntimeError(
            "C build failed:\n" + (result.stdout or "") + (result.stderr or "")
        )
    return _DLL_PATH


def _load() -> ctypes.CDLL:
    global _lib
    if _lib is not None:
        return _lib
    ensure_built()
    lib = ctypes.CDLL(str(_DLL_PATH))

    def _sig(fn, argtypes):
        fn.argtypes = argtypes
        fn.restype = None

    _sig(lib.comp_init, [ctypes.POINTER(_Comp), ctypes.c_double, ctypes.c_double])
    _sig(lib.comp_update, [ctypes.POINTER(_Comp), ctypes.c_double,
                           _C_DOUBLE_P, _C_DOUBLE_P, _C_DOUBLE_P])
    _sig(lib.madgwick_init, [ctypes.POINTER(_Madgwick), ctypes.c_double])
    _sig(lib.madgwick_update, [ctypes.POINTER(_Madgwick), ctypes.c_double,
                               _C_DOUBLE_P, _C_DOUBLE_P, _C_DOUBLE_P])
    _sig(lib.ekf_init, [ctypes.POINTER(_EKF), ctypes.c_double, ctypes.c_double])
    _sig(lib.ekf_update, [ctypes.POINTER(_EKF), ctypes.c_double,
                          _C_DOUBLE_P, _C_DOUBLE_P, _C_DOUBLE_P])
    _lib = lib
    return lib


def is_available() -> bool:
    """True if the C library can be built/loaded on this machine."""
    try:
        _load()
        return True
    except Exception:
        return False


class _CFilterBase(AttitudeFilter):
    """Shared plumbing: keep dt bookkeeping in Python, math in C."""

    def __init__(self, *, default_dt: float = 1.0 / 100.0) -> None:
        super().__init__(default_dt=default_dt)
        self._lib = _load()
        self._q_out = (ctypes.c_double * 4)()
        self._state = self._make_state()

    def _make_state(self):  # -> ctypes.Structure
        raise NotImplementedError

    def _c_update(self, dt, accel_p, gyro_p):
        raise NotImplementedError

    def _step(self, sample, dt):
        accel_p = sample.accel.ctypes.data_as(_C_DOUBLE_P)
        gyro_p = sample.gyro.ctypes.data_as(_C_DOUBLE_P)
        self._c_update(dt, accel_p, gyro_p)
        return np.ctypeslib.as_array(self._q_out).copy()


class CComplementaryFilter(_CFilterBase):
    name = "Complementary (C)"

    def __init__(self, *, alpha=0.98, accel_reject=0.25, default_dt=1.0 / 100.0):
        self._params = (alpha, accel_reject)
        super().__init__(default_dt=default_dt)

    def _make_state(self):
        s = _Comp()
        self._lib.comp_init(ctypes.byref(s), *self._params)
        return s

    def _c_update(self, dt, ap, gp):
        self._lib.comp_update(ctypes.byref(self._state), dt, ap, gp, self._q_out)


class CMadgwickFilter(_CFilterBase):
    name = "Madgwick (C)"

    def __init__(self, *, beta=0.1, default_dt=1.0 / 100.0):
        self._params = (beta,)
        super().__init__(default_dt=default_dt)

    def _make_state(self):
        s = _Madgwick()
        self._lib.madgwick_init(ctypes.byref(s), *self._params)
        return s

    def _c_update(self, dt, ap, gp):
        self._lib.madgwick_update(ctypes.byref(self._state), dt, ap, gp, self._q_out)


class CEKFFilter(_CFilterBase):
    name = "EKF (C)"

    def __init__(self, *, process_var=1e-6, accel_var=1e-2, default_dt=1.0 / 100.0):
        self._params = (process_var, accel_var)
        super().__init__(default_dt=default_dt)

    def _make_state(self):
        s = _EKF()
        self._lib.ekf_init(ctypes.byref(s), *self._params)
        return s

    def _c_update(self, dt, ap, gp):
        self._lib.ekf_update(ctypes.byref(self._state), dt, ap, gp, self._q_out)


C_FILTERS = {
    "complementary": CComplementaryFilter,
    "madgwick": CMadgwickFilter,
    "ekf": CEKFFilter,
}
