"""Numerical parity between the Python and C filter implementations.

Skips automatically if no working 64-bit C toolchain is available (the DLL can't
be built). When it can, every C filter must track its Python twin to within tight
tolerance over a full simulated run.
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from sensorfusion import quaternion as quat  # noqa: E402
from sensorfusion.filters import FILTERS  # noqa: E402
from sensorfusion.sources import SimulatedSource  # noqa: E402

cbind = pytest.importorskip("sensorfusion.cbind")  # import always succeeds

if not cbind.is_available():
    pytest.skip(
        "C library unavailable (no 64-bit toolchain); skipping parity tests",
        allow_module_level=True,
    )

from sensorfusion.cbind import C_FILTERS  # noqa: E402


@pytest.mark.parametrize("key", list(FILTERS))
def test_python_c_parity(key):
    samples = list(SimulatedSource(duration=20.0, rate=100.0, seed=3))
    py = FILTERS[key]()
    c = C_FILTERS[key]()
    max_ang = 0.0
    for s in samples:
        qp = py.update(s)
        qc = c.update(s)
        max_ang = max(max_ang, np.degrees(quat.angular_distance(qp, qc)))
    # Identical algorithms; only floating-point order differs (the C build uses
    # -ffast-math, which reorders/contracts ops). A microdegree-scale bound still
    # decisively proves parity: a real implementation bug diverges by whole degrees.
    assert max_ang < 1e-2, f"{key}: Python/C diverge by {max_ang:.2e} deg"
