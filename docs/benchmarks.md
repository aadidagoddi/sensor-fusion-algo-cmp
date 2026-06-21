# Benchmarks — computational cost

**Code:** [`benchmark.py`](../src/sensorfusion/benchmark.py) (Python-driven) ·
[`c/benchmark.c`](../c/benchmark.c) (pure C)

## Methodology

- A fixed batch of pre-built `IMUSample` objects is generated **once**, so data
  generation never enters the timed region.
- Each filter processes the whole batch `repeats` times; we keep the **fastest**
  pass (least perturbed by OS scheduling) and divide by the sample count to get
  nanoseconds per update.
- The C numbers reported by `python -m sensorfusion benchmark` **include the
  ctypes/FFI call overhead** — they measure the realistic cost of *calling* the C
  filter from Python, which is what the live app does. `c/benchmark.c` measures
  the same math with **no FFI**, isolating the algorithm cost from the boundary.

Run it:

```bash
python -m sensorfusion benchmark --samples 200000 --repeats 5     # Python (+ C if built)
python -m sensorfusion benchmark --no-c                           # force Python only
c\build\sensorfusion_bench.exe                                    # pure C, no FFI
```

## Measured results

Best of 5 passes over 200,000 samples (CPython 3.14, numpy 2.4, MinGW-w64 UCRT
gcc `-O3 -ffast-math`, single core). Absolute numbers are machine-dependent — the
**ratios** are the point.

| Filter        | Python (numpy) | C via ctypes | Pure C (no FFI) |
|---------------|---------------:|-------------:|----------------:|
| Complementary |     60,300 ns  |   12,000 ns  |       **180 ns** |
| Madgwick      |     23,400 ns  |   11,800 ns  |        **56 ns** |
| EKF           |     52,100 ns  |   11,800 ns  |       **169 ns** |

Three regimes, three different bottlenecks:

### Python (numpy): per-op interpreter overhead

Each `update()` issues dozens of small numpy operations, and the cost is
dominated by Python/numpy dispatch, not arithmetic. So the ranking tracks
**op count**: Madgwick (just `Jᵀf` + one normalization) is ~2.5× cheaper than
the complementary filter (rotation matrix + cross product + `atan2` + axis-angle)
and the EKF (4×4 products + 3×3 inverse).

### C via ctypes: the FFI boundary dominates

All three collapse to **~12 µs** — not because the math is equal, but because a
single `ctypes` call + array marshalling costs ~12 µs and **swamps** the actual
computation. The speedup over Python is real (Complementary 5.0×, EKF 4.4×,
Madgwick only 2.0× since it was already cheap), but you are mostly measuring the
boundary, not the algorithm. *Lesson: calling into C per-sample from Python only
pays off if the per-call work is large, or if you cross the boundary in batches.*

### Pure C: the math itself

With no FFI, the true cost emerges — **56–180 ns/update**, i.e. 5.6–18 million
updates/second. The per-algorithm ratios return (Madgwick ~3× cheaper than the
others, matching the Python ranking), and pure C is **130–400× faster** than the
numpy implementation. This is the number that matters for an embedded target,
where the filter runs in C with no Python in sight.

> **Reproduce:** build the DLL (`python -m sensorfusion benchmark` builds it
> automatically via a detected 64-bit MinGW-w64, or run `c\build.bat` for MSVC),
> then run the table's three columns with the three commands above. See
> [the toolchain note](#building-the-c-library) below if the C build is skipped.

## Building the C library

The C numbers require a working **64-bit** C toolchain (the DLL must match 64-bit
Python). Two supported paths:

- **MinGW-w64 (recommended, self-contained):** `cbind/ensure_built()` auto-detects
  a 64-bit gcc (e.g. MSYS2 `C:\msys64\ucrt64\bin\gcc.exe`) and builds a static,
  dependency-free DLL — no Windows SDK needed. This is what `python -m sensorfusion
  benchmark` uses.
- **MSVC:** `c\build.bat` uses the Visual Studio Build Tools — but it needs the
  **Windows SDK** installed (for `math.h`/UCRT). If the SDK is absent, prefer the
  MinGW path above.

Note the on-PATH MinGW.org `gcc` may be 32-bit (`-dumpmachine` = `mingw32`); that
build cannot be loaded by 64-bit Python. The benchmark and live app fall back to
Python-only automatically when no usable toolchain is found.
