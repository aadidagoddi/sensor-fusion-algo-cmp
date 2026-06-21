# sensor-fusion-algo-cmp

Three IMU attitude-estimation algorithms — **complementary filter**, **Madgwick
filter**, and an **Extended Kalman Filter** — implemented from scratch, run in
parallel on the same data, and compared for accuracy and computational cost.

Built around a **Seeed XIAO nRF52840 Sense** (6-axis LSM6DS3TR-C) streaming over
BLE, but everything also runs against a built-in simulator with **no hardware
required**.

```
 ┌────────────┐      ┌───────────────┐     ┌──────── Complementary ─┐
 │  XIAO BLE  │      │               │ ──► │  Madgwick              │ ──►  live
 │  ── or ──  │ ───► │  IMUSample    │ ──► │  EKF                   │      parallel
 │  simulator │      │  (accel,gyro) │ ──► │  (Python + C ports)    │ ──►  viz +
 └────────────┘      └───────────────┘     └────────────────────────┘     benchmark
```

## Features

- **Three filters from scratch**, sharing one quaternion convention, each with a
  pure-Python and a C implementation (see [the math docs](docs/overview.md)).
- **Live parallel visualization**: each filter's 3D orientation plus overlaid
  roll/pitch/yaw time series, with per-update cost shown live.
- **Pluggable sources**: simulated (with ground truth), CSV replay, and live BLE.
- **Benchmark harness** comparing per-update cost, Python vs C, plus a pure-C
  no-FFI benchmark.
- **Custom BLE firmware** for the XIAO nRF52840 Sense.

## Install

```bash
python -m pip install -r requirements.txt        # numpy, matplotlib (+ bleak for BLE)
python -m pip install -e .                        # makes `python -m sensorfusion` work
```

Python ≥ 3.10. The live BLE source additionally needs `bleak`. If you'd rather not
install the package, prefix commands with `PYTHONPATH=src` (Windows PowerShell:
`$env:PYTHONPATH="src"`).

## Quick start (no hardware)

```bash
# Live comparison of all three filters on simulated motion
python -m sensorfusion run --source sim

# Just two of them
python -m sensorfusion run --source sim --filters madgwick,ekf

# Benchmark per-update cost (Python; adds C automatically if the DLL is built)
python -m sensorfusion benchmark
```

## With the XIAO nRF52840 Sense

1. Flash the firmware in [`firmware/`](firmware/README.md) (Arduino IDE, "Seeed
   nRF52 Boards").
2. Confirm the host sees it and stream:

```bash
python -m sensorfusion scan                            # find "XIAO-IMU"
python -m sensorfusion run --source ble                # live fusion from the board
python -m sensorfusion run --source ble --calibrate 1  # remove gyro bias first (hold still 1s)
python -m sensorfusion record --source ble --out run.csv --duration 30
python -m sensorfusion run --source replay --file run.csv
```

`--calibrate SECONDS` holds the board still at startup, estimates the gyro bias,
and subtracts it from every sample — the highest-leverage way to cut 6-axis yaw
drift without a magnetometer. See [docs/overview.md](docs/overview.md#gyro-bias-and-yaw-drift).

## Building the C filters

The C ports compile to a 64-bit DLL that the Python side loads via `ctypes`:

```bat
c\build.bat            :: needs a 64-bit MSVC (+ Windows SDK) or 64-bit MinGW-w64
```

Everything works in pure Python without this; the DLL only adds the C benchmark
column and the C filter variants. See
[docs/benchmarks.md](docs/benchmarks.md) for toolchain notes.

## Layout

```
firmware/            Arduino BLE IMU streamer for the XIAO nRF52840 Sense
src/sensorfusion/
  quaternion.py      quaternion algebra (mirrors c/quaternion.h)
  types.py           IMUSample + unit/frame conventions
  protocol.py        BLE packet format (shared with firmware)
  filters/           complementary.py, madgwick.py, ekf.py, base.py
  sources/           simulated.py, replay.py, ble.py
  engine.py          runs N filters over a source on a background thread
  app.py             live parallel matplotlib visualization
  benchmark.py       per-update cost harness (Python + C)
  cbind/             ctypes bindings to the C DLL
  cli.py             `python -m sensorfusion ...`
c/                   C implementations + build.bat + pure-C benchmark
docs/                the math behind each algorithm + benchmark writeup
tests/               convergence + quaternion round-trip (+ C parity)
```

## The math

Careful derivations for each algorithm, plus the shared conventions and the
"why does yaw drift" story, live in [`docs/`](docs/overview.md):
[overview](docs/overview.md) · [complementary](docs/complementary.md) ·
[Madgwick](docs/madgwick.md) · [EKF](docs/ekf.md) · [benchmarks](docs/benchmarks.md).

## Tests

```bash
python -m pytest          # filter convergence, quaternion round-trip, C parity (if built)
```
