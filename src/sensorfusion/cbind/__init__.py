"""ctypes bindings to the C filter implementations (the hot-path build).

Importing this package does not require the DLL; call :func:`ensure_built` or
construct one of the C filters, which build the DLL on demand.
"""

from .native import (
    CComplementaryFilter,
    CEKFFilter,
    CMadgwickFilter,
    C_FILTERS,
    ensure_built,
    is_available,
)

__all__ = [
    "CComplementaryFilter",
    "CMadgwickFilter",
    "CEKFFilter",
    "C_FILTERS",
    "ensure_built",
    "is_available",
]
