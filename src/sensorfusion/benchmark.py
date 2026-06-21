"""Benchmark the per-update computational cost of each filter.

Methodology
-----------
A fixed batch of pre-built :class:`~sensorfusion.types.IMUSample` objects is
generated once (so data generation never enters the timed region). Each filter
then processes the whole batch ``repeats`` times; we keep the *fastest* run
(least affected by OS scheduling jitter) and divide by the sample count to get
nanoseconds per update.

The C numbers include the ctypes call overhead, i.e. they reflect the realistic
cost of *calling* the C filter from Python — which is what the live app actually
does. A pure-C figure (no FFI) is available via ``c/benchmark.c``.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

from .filters import FILTERS
from .sources import SimulatedSource
from .types import IMUSample


@dataclass
class BenchResult:
    name: str
    lang: str            # "Python" or "C"
    ns_per_update: float
    updates_per_s: float


def _make_batch(n: int) -> list[IMUSample]:
    """Pre-materialize n realistic samples (looping a 30 s sim if needed)."""
    samples: list[IMUSample] = []
    while len(samples) < n:
        src = SimulatedSource(duration=30.0, rate=max(100.0, n / 30.0), seed=len(samples))
        samples.extend(iter(src))
    return samples[:n]


def _time_filter(filt, batch: list[IMUSample], repeats: int) -> float:
    """Return the best-of-`repeats` nanoseconds-per-update for one filter."""
    best = float("inf")
    for _ in range(repeats):
        filt.reset()
        t0 = time.perf_counter_ns()
        for s in batch:
            filt.update(s)
        elapsed = time.perf_counter_ns() - t0
        best = min(best, elapsed / len(batch))
    return best


def run_benchmark(
    *, n_samples: int = 200_000, repeats: int = 5, include_c: bool = True
) -> list[BenchResult]:
    """Run the benchmark and print a comparison table."""
    print(f"Generating {n_samples:,} samples ...")
    batch = _make_batch(n_samples)

    # Collect (label, lang, factory) entries.
    entries: list[tuple[str, str, type]] = [
        (cls.name, "Python", cls) for cls in FILTERS.values()
    ]

    c_available = False
    if include_c:
        try:
            from .cbind import C_FILTERS, ensure_built, is_available

            if is_available():
                ensure_built()
                c_available = True
                entries += [(cls.name, "C", cls) for cls in C_FILTERS.values()]
            else:
                print("C library unavailable (no working 64-bit toolchain); "
                      "benchmarking Python only.")
        except Exception as exc:  # build/import failure -> Python only
            print(f"Skipping C benchmark: {exc}")

    print(f"Timing (best of {repeats} passes over {n_samples:,} samples)...\n")
    results: list[BenchResult] = []
    for label, lang, cls in entries:
        ns = _time_filter(cls(), batch, repeats)
        results.append(BenchResult(label, lang, ns, 1e9 / ns))

    _print_table(results, c_available)
    return results


def _print_table(results: list[BenchResult], c_available: bool) -> None:
    print(f"{'Filter':<22}{'Lang':<8}{'ns/update':>12}{'updates/s':>15}")
    print("-" * 57)
    for r in results:
        print(f"{r.name:<22}{r.lang:<8}{r.ns_per_update:>12.1f}{r.updates_per_s:>15,.0f}")

    if c_available:
        print("\nC vs Python speedup (same algorithm):")
        py = {r.name.replace(" (C)", ""): r for r in results if r.lang == "Python"}
        for r in results:
            if r.lang != "C":
                continue
            base = py.get(r.name.replace(" (C)", ""))
            if base:
                print(f"  {r.name:<20} {base.ns_per_update / r.ns_per_update:5.2f}x faster")
