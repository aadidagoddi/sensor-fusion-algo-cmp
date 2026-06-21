# Conventions and shared kinematics

Every filter, source, and the firmware agree on the units and frames below. Get
these wrong and the corrections fight the prediction (a sign error makes a filter
diverge instead of converge — see the note in
[`complementary.py`](../src/sensorfusion/filters/complementary.py)).

## Units

| Quantity      | Unit    | Notes                                             |
|---------------|---------|---------------------------------------------------|
| Accelerometer | g       | ≈ 1.0 magnitude at rest; only the *direction* is used, so the scale cancels. |
| Gyroscope     | rad/s   | Firmware sends deg/s; the BLE parser converts.    |
| Time          | s       | Monotonic; filters use the actual dt between samples. |

## Frames

- **Body frame** — right-handed, fixed to the board (LSM6DS3 silkscreen axes).
- **World frame** — right-handed, **Z up**. Gravity points along world −Z, so a
  *stationary* accelerometer measures the reaction (specific force) along world
  **+Z**. The normalized gravity reference is therefore `GRAVITY_REF = [0,0,1]`.

## Orientation quaternion

`q = [w, x, y, z]` (scalar first), unit length, Hamilton product. It is the
**body-to-world** attitude:

$$ v_\text{world} = q \otimes v_\text{body} \otimes q^* $$

Its rotation matrix `R(q)` maps body vectors to the world frame. The quantity
that ties the accelerometer to the state is the gravity direction **expressed in
the body frame**, which is the third row of `R(q)`:

$$ g_\text{body}(q) = R(q)^\top [0,0,1]^\top =
\begin{bmatrix} 2(xz - wy) \\ 2(yz + wx) \\ 1 - 2(x^2 + y^2) \end{bmatrix} $$

At rest the accelerometer should read exactly this. All three filters use
`g_body(q)` as the bridge between the measured gravity direction and the
orientation state — they differ only in *how* they apply the correction.

## Gyroscope kinematics

The quaternion rate of change for a body angular velocity `ω` (rad/s) is

$$ \dot q = \tfrac{1}{2}\, q \otimes [0, \omega] . $$

Two ways to advance the state by `ω` over `dt` appear in the code:

- **First-order**: `q ← q + \dot q\, dt`, then renormalize (used by Madgwick and
  the EKF measurement-free path; cheap, slight drift at large rates).
- **Exact exponential map**: `q ← q \otimes \exp(\tfrac12[0,\omega]dt)` via
  `from_axis_angle(ω dt)` — used by `quaternion.integrate` (complementary filter,
  EKF prediction). Exact for constant `ω`, no first-order drift.

## The yaw caveat (why this is a 6-axis story)

Gravity is invariant to rotation about the vertical. With only an accelerometer
and gyro (no magnetometer), **yaw is unobservable**: nothing external corrects
it, so it integrates gyro bias and drifts. All three filters track roll and pitch
to a fraction of a degree but let yaw wander — by design. Adding a magnetometer
(9-axis / MARG) would make yaw observable; that is the natural next extension.

## Gyro bias and yaw drift

A stationary MEMS gyro reads a small constant offset (bias) rather than zero —
this board measured ≈ 4.5°/s on one axis. On the observable axes (roll, pitch)
the accelerometer feedback absorbs it, but on **yaw** there is no feedback, so the
bias integrates directly into the drift rate: 4.5°/s of bias is 4.5°/s of yaw
walk. This is why, with a well-tuned 6-axis filter, the residual error shows up
**almost entirely as yaw**.

`CalibratedSource` (`--calibrate SECONDS`) estimates the bias by averaging the
gyro over a still warmup window and subtracts it from every sample, which cuts
the yaw drift roughly in proportion to how much of it was bias. It includes a
stationarity check (gyro spread + accel magnitude) so it refuses to "calibrate"
on a moving board. See [`calibration.py`](../src/sensorfusion/calibration.py).

This *slows* yaw drift but cannot make yaw absolute — residual bias still
integrates. Only a magnetometer (9-axis / MARG) gives yaw an external reference
and bounds the drift for good.

See the per-algorithm docs:
[complementary](complementary.md) · [Madgwick](madgwick.md) · [EKF](ekf.md) ·
[benchmarks](benchmarks.md).
